using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Threading;

namespace Acquire
{
    internal sealed class RealtimePointCloudStats
    {
        public long Datagrams;
        public long InvalidDatagrams;
        public long Frames;
        public long MissingFrames;
        public long BadFrames;
        public long DuplicatePoints;
        public long Points;
        public double Fps;
        public double FirstRelMs = double.NaN;
        public double LastRelMs = double.NaN;
        public double LastPacketRelMs = double.NaN;
        public bool PeerOnline;
        public string Error = "";
        public string LastFile = "";
    }

    /// <summary>
    /// ADT7880/ZU5EV SDK PDC v1/v2 realtime point-cloud receiver.
    /// UDP datagrams are reassembled by sequence/offset and each completed frame
    /// is written as an ASF-compatible float32 (N,6) NPY file.
    /// </summary>
    internal sealed class RealtimePointCloudSink : IDisposable
    {
        private const uint Magic = 0x31434450; // PDC1
        private const uint GoodStatus = 0x44344452;
        private readonly object _gate = new object();
        private readonly object _slotsGate = new object();
        private readonly TakeWriter _take;
        private readonly Timebase _tb;
        private readonly LatestPreview<RadarCloudFrame> _preview;
        private readonly Action<string> _log;
        private readonly Action<RadarFrameStat> _frameClosed;
        private readonly Dictionary<uint, Slot> _slots = new Dictionary<uint, Slot>();
        private readonly Queue<Stamp> _recent = new Queue<Stamp>();
        private readonly RealtimePointCloudStats _stats = new RealtimePointCloudStats();
        private readonly string _sourceIp;
        private readonly string _localIp;
        private readonly int _port;
        private Socket _socket;
        private Thread _thread;
        private volatile bool _stop;
        private uint? _lastSequence;
        private uint _txErrors;
        private int _fileSequence;
        private bool _running;
        private bool _frameSessionArmed;
        private bool _disposed;

        private sealed class Slot
        {
            public uint Sequence, Status, Tick, BoardTimestamp, ClusterCount;
            public int Version;
            public double CreatedMs;
            public RadarCloudPoint[] Points;
            public bool[] Seen;
            public int Count;
        }

        private struct Stamp { public uint Sequence, BoardTimestamp; }

        public RealtimePointCloudSink(TakeWriter take, Timebase tb,
            LatestPreview<RadarCloudFrame> preview, Action<string> log,
            string localIp, int port, string sourceIp, Action<RadarFrameStat> frameClosed = null)
        {
            _take = take; _tb = tb; _preview = preview; _log = log ?? delegate { };
            _localIp = string.IsNullOrEmpty(localIp) ? "0.0.0.0" : localIp;
            _port = port <= 0 ? 5001 : port;
            _sourceIp = sourceIp ?? "192.168.221.2";
            _frameClosed = frameClosed;
        }

        public bool IsRunning { get { lock (_gate) return _running; } }
        public RealtimePointCloudStats Snapshot()
        {
            lock (_gate)
            {
                return new RealtimePointCloudStats {
                    Datagrams=_stats.Datagrams, InvalidDatagrams=_stats.InvalidDatagrams,
                    Frames=_stats.Frames, MissingFrames=_stats.MissingFrames,
                    BadFrames=_stats.BadFrames, DuplicatePoints=_stats.DuplicatePoints,
                    Points=_stats.Points, Fps=_stats.Fps, FirstRelMs=_stats.FirstRelMs,
                    LastRelMs=_stats.LastRelMs, LastPacketRelMs=_stats.LastPacketRelMs,
                    PeerOnline=_stats.PeerOnline, Error=_stats.Error, LastFile=_stats.LastFile
                };
            }
        }

        public void ArmFrameSession()
        {
            lock (_slotsGate) _slots.Clear();
            lock (_gate)
            {
                _lastSequence = null;
                _recent.Clear();
                _stats.Frames = 0;
                _stats.MissingFrames = 0;
                _stats.BadFrames = 0;
                _stats.DuplicatePoints = 0;
                _stats.Points = 0;
                _stats.Fps = 0;
                _stats.FirstRelMs = double.NaN;
                _stats.LastRelMs = double.NaN;
                _frameSessionArmed = true;
            }
        }

        public void Start()
        {
            lock (_gate)
            {
                if (_running) throw new InvalidOperationException("实时点云已在接收");
                _take.EnsureRadarPointCloudDirectory();
                _take.CreateRadarPointCloudIndex();
                _stop = false; _running = true;
            }
            _thread = new Thread(ReceiveLoop) { IsBackground = true, Name = "Acquire realtime radar point cloud" };
            _thread.Start();
            _log("板端实时点云：监听 UDP " + _localIp + ":" + _port + "，只接受 " + _sourceIp);
        }

        private void ReceiveLoop()
        {
            try
            {
                Socket socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
                socket.ReceiveBufferSize = 8 * 1024 * 1024;
                socket.ReceiveTimeout = 250;
                socket.Bind(new IPEndPoint(IPAddress.Parse(_localIp), _port));
                _socket = socket;
                byte[] buffer = new byte[65535];
                while (!_stop)
                {
                    try
                    {
                        EndPoint remote = new IPEndPoint(IPAddress.Any, 0);
                        int length = socket.ReceiveFrom(buffer, 0, buffer.Length, SocketFlags.None, ref remote);
                        double now = _tb.ElapsedMs;
                        IPEndPoint peer = remote as IPEndPoint;
                        if (peer == null || (!string.IsNullOrEmpty(_sourceIp) && peer.Address.ToString() != _sourceIp)) continue;
                        lock (_gate) { _stats.Datagrams++; _stats.LastPacketRelMs = now; _stats.PeerOnline = true; }
                        Process(buffer, length, now);
                    }
                    catch (SocketException ex)
                    {
                        if (!_stop && ex.SocketErrorCode != SocketError.TimedOut) SetError("UDP 接收错误：" + ex.Message);
                    }
                    Cleanup(_tb.ElapsedMs);
                }
            }
            catch (Exception ex) { if (!_stop) SetError("实时点云监听失败：" + ex.Message); }
            finally
            {
                Socket socket = _socket; _socket = null;
                if (socket != null) try { socket.Close(); } catch { }
                lock (_gate) { _running = false; }
            }
        }

        private void Process(byte[] data, int length, double now)
        {
            if (length < 36 || ReadU(data,0) != Magic) { Invalid(); return; }
            uint versionWord=ReadU(data,4);
            if (versionWord != 1 && versionWord != 2) { Invalid(); return; }
            int version=(int)versionWord, header=version==2?40:36, stride=version==2?28:24,
                maxPoints=version==2?50:56;
            if (length < header) { Invalid(); return; }
            uint seq=ReadU(data,8), status=ReadU(data,12), tick=ReadU(data,16), stamp=ReadU(data,20),
                totalWord=ReadU(data,24), offsetWord=ReadU(data,28), countWord=ReadU(data,32), clusters=version==2?ReadU(data,36):0;
            if (seq == uint.MaxValue)
            {
                if (totalWord != 0) { Invalid(); return; }
                lock (_gate) { _txErrors=status; _stats.PeerOnline=true; }
                return;
            }
            lock (_gate) if (!_frameSessionArmed) return;
            if (totalWord > 300 || offsetWord > totalWord || countWord > totalWord-offsetWord ||
                countWord > (uint)maxPoints || clusters > totalWord || length != header + (int)countWord*stride ||
                (totalWord > 0 && countWord == 0)) { Invalid(); return; }
            Slot slot;
            lock (_slotsGate)
            {
                if (!_slots.TryGetValue(seq, out slot))
                {
                    if (_slots.Count >= 32)
                    {
                        uint oldest = 0; double oldestMs = double.MaxValue;
                        foreach (KeyValuePair<uint, Slot> item in _slots)
                            if (item.Value.CreatedMs < oldestMs) { oldest = item.Key; oldestMs = item.Value.CreatedMs; }
                        _slots.Remove(oldest);
                    }
                    int total=(int)totalWord;
                    slot=new Slot { Sequence=seq, Status=status, Tick=tick, BoardTimestamp=stamp, ClusterCount=clusters,
                        Version=version, CreatedMs=now, Points=new RadarCloudPoint[total], Seen=new bool[total] };
                    _slots.Add(seq, slot);
                }
                if (slot.Status!=status || slot.Tick!=tick || slot.BoardTimestamp!=stamp || slot.Version!=version ||
                    slot.ClusterCount!=clusters || slot.Points.Length!=(int)totalWord) { _slots.Remove(seq); Invalid(); return; }
                for (int i=0;i<(int)countWord;i++)
                {
                    int p=header+i*stride, row=(int)offsetWord+i;
                    RadarCloudPoint point=new RadarCloudPoint { X=ReadF(data,p), Y=ReadF(data,p+4), Z=ReadF(data,p+8),
                        MagnitudeDb=ReadF(data,p+12), RangeMeters=ReadF(data,p+16), VelocityMetersPerSecond=ReadF(data,p+20),
                        Cluster=version==2?ReadU(data,p+24):0 };
                    if (!Finite(point.X)||!Finite(point.Y)||!Finite(point.Z)||!Finite(point.MagnitudeDb)||
                        !Finite(point.RangeMeters)||!Finite(point.VelocityMetersPerSecond)||point.Cluster>clusters) { _slots.Remove(seq); Invalid(); return; }
                    if (slot.Seen[row]) { _stats.DuplicatePoints++; if (!slot.Points[row].Equals(point)) { _slots.Remove(seq); Invalid(); return; } }
                    else { slot.Seen[row]=true; slot.Points[row]=point; slot.Count++; }
                }
                if (slot.Count != slot.Points.Length) return;
                if (clusters != 0)
                {
                    HashSet<uint> labels = new HashSet<uint>();
                    for (int i=0;i<slot.Points.Length;i++) if (slot.Points[i].Cluster>0) labels.Add(slot.Points[i].Cluster);
                    if (labels.Count != clusters) { _slots.Remove(seq); Invalid(); return; }
                }
                _slots.Remove(seq);
            }
            Publish(slot, now);
        }

        private void Publish(Slot slot, double now)
        {
            lock (_gate)
            {
                if (_lastSequence.HasValue)
                {
                    uint delta=unchecked(slot.Sequence-_lastSequence.Value);
                    if (slot.Sequence < 10 && slot.Sequence < _lastSequence.Value && now-_stats.LastRelMs > 1000.0)
                    {
                        _lastSequence=null;
                        _recent.Clear();
                    }
                    delta=_lastSequence.HasValue?unchecked(slot.Sequence-_lastSequence.Value):1;
                    if (delta==0 || delta>0x80000000U) return;
                    if (delta>1) _stats.MissingFrames += delta-1;
                }
                _lastSequence=slot.Sequence;
                if (slot.Status!=GoodStatus) { _stats.BadFrames++; return; }
                _stats.Frames++; _stats.Points+=slot.Points.Length;
                if (double.IsNaN(_stats.FirstRelMs)) _stats.FirstRelMs=now;
                _stats.LastRelMs=now;
                _recent.Enqueue(new Stamp { Sequence=slot.Sequence, BoardTimestamp=slot.BoardTimestamp });
                while (_recent.Count>46) _recent.Dequeue();
                if (_recent.Count>=2) { Stamp first=_recent.Peek(); uint us=unchecked(slot.BoardTimestamp-first.BoardTimestamp); uint df=unchecked(slot.Sequence-first.Sequence); if(us>0&&df<0x80000000U)_stats.Fps=df*1000000.0/us; }
            }
            int n=Interlocked.Increment(ref _fileSequence);
            string name=n.ToString("D6",CultureInfo.InvariantCulture)+".npy";
            string path=Path.Combine(_take.RadarPointCloudDirectory,name);
            NpyWriter.WriteRadar(path,slot.Points);
            double rel=now;
            _take.AddRadarPointCloud(n, slot.Sequence, slot.Status, slot.BoardTimestamp, rel, name, slot.Points.Length);
            _take.AddRow("radar", n, rel, "radar/" + name);
            RadarFrameStat frameStat = new RadarFrameStat { FrameNumber=n, FirstRelMs=rel, LastRelMs=rel,
                Received=1, Expected=1, Missing=0 };
            _take.AddRadarFrame(frameStat);
            if (_frameClosed != null) _frameClosed(frameStat);
            lock (_gate) _stats.LastFile="radar/"+name;
            if (_preview!=null) _preview.Publish(new RadarCloudFrame { Points=slot.Points, Count=slot.Points.Length, Sequence=slot.Sequence, Status=slot.Status, BoardTimestampMicroseconds=slot.BoardTimestamp, ClusterCount=slot.ClusterCount, Version=slot.Version, ReceivedAtMs=now });
        }

        private void Cleanup(double now)
        {
            lock (_slotsGate)
            {
                List<uint> expired=null;
                foreach (KeyValuePair<uint,Slot> item in _slots) if(now-item.Value.CreatedMs>350.0){if(expired==null)expired=new List<uint>();expired.Add(item.Key);}
                if(expired!=null) foreach(uint id in expired)_slots.Remove(id);
            }
            lock (_gate) if (now-_stats.LastPacketRelMs>2000.0) _stats.PeerOnline=false;
        }

        private void Invalid(){lock(_gate)_stats.InvalidDatagrams++;}
        private void SetError(string error){lock(_gate)_stats.Error=error;_log(error);}
        private static uint ReadU(byte[] b,int o){return (uint)(b[o]|b[o+1]<<8|b[o+2]<<16|b[o+3]<<24);}
        private static float ReadF(byte[] b,int o){return BitConverter.ToSingle(b,o);}
        private static bool Finite(float v){return !float.IsNaN(v)&&!float.IsInfinity(v);}

        public RealtimePointCloudStats Stop()
        {
            _stop=true; Socket socket=_socket; if(socket!=null)try{socket.Close();}catch{}
            if(_thread!=null&&_thread.IsAlive)try{_thread.Join(2000);}catch{}
            _thread=null; lock(_gate)_running=false;
            return Snapshot();
        }
        public void Dispose(){if(_disposed)return;_disposed=true;Stop();}
    }

    internal static class NpyWriter
    {
        public static void WriteRadar(string path, RadarCloudPoint[] points)
        {
            string tmp=path+"."+Guid.NewGuid().ToString("N")+".tmp";
            try
            {
                WriteHeaderAndRows(tmp, points==null?0:points.Length, 6, delegate(BinaryWriter w,int i){RadarCloudPoint p=points[i];w.Write(p.X);w.Write(p.Y);w.Write(p.Z);w.Write(p.MagnitudeDb);w.Write(p.VelocityMetersPerSecond);w.Write((float)p.Cluster);});
                File.Move(tmp,path);
            }
            finally{if(File.Exists(tmp))try{File.Delete(tmp);}catch{}}
        }
        public static void WriteLidar(string path, List<LidarPoint> points)
        {
            string tmp=path+"."+Guid.NewGuid().ToString("N")+".tmp";
            try
            {
                WriteHeaderAndRows(tmp,points==null?0:points.Count,4,delegate(BinaryWriter w,int i){LidarPoint p=points[i];w.Write(p.X);w.Write(p.Y);w.Write(p.Z);w.Write((float)p.Reflectivity);});
                File.Move(tmp,path);
            }
            finally{if(File.Exists(tmp))try{File.Delete(tmp);}catch{}}
        }
        private static void WriteHeaderAndRows(string path,int rows,int cols,Action<BinaryWriter,int> write)
        {
            string header="{'descr': '<f4', 'fortran_order': False, 'shape': ("+rows.ToString(CultureInfo.InvariantCulture)+", "+cols.ToString(CultureInfo.InvariantCulture)+"), }";
            int padding=(64-(10+header.Length+1)%64)%64; byte[] hb=System.Text.Encoding.ASCII.GetBytes(header+new string(' ',padding)+"\n");
            using(FileStream fs=new FileStream(path,FileMode.CreateNew,FileAccess.Write,FileShare.None))
            using(BinaryWriter w=new BinaryWriter(fs))
            {w.Write(new byte[]{0x93,(byte)'N',(byte)'U',(byte)'M',(byte)'P',(byte)'Y',1,0});w.Write((ushort)hb.Length);w.Write(hb);for(int i=0;i<rows;i++)write(w,i);}
        }
    }
}
