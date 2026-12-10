using System;
using System.Collections.Generic;
using System.Threading;

namespace Acquire
{
    /// <summary>空闲状态下直接预览板端 PDC v1/v2 点云，不保存文件。</summary>
    internal sealed class IdleRadarPreview : IDisposable
    {
        private readonly Action<string> _log;
        private readonly object _gate = new object();
        private Adt7880PointCloudReceiver _receiver;
        private SerialControl _serial;
        private bool _streaming;
        private string _status = "未启动";

        public IdleRadarPreview(Action<string> log) { _log = log ?? delegate { }; }

        public void Start(string localIp, int localPort, string boardIp)
        {
            Stop();
            try
            {
                if (localIp != "0.0.0.0" || localPort != 5001 || boardIp != "192.168.221.2")
                    throw new InvalidOperationException("板端实时点云固定监听 0.0.0.0:5001，来源 192.168.221.2");
                RadarNetwork.ValidateLocalAddress("192.168.221.100");
                _receiver = new Adt7880PointCloudReceiver(_log);
                _receiver.Start();
                SetStatus("仅监听 ADT7880 心跳/点云；正式采集时才发送 Stop/Start");
            }
            catch (Exception ex)
            {
                SetStatus("雷达空闲预览失败：" + DynHelper.DescribeException(ex));
                _log(_status);
                StopResources(false);
            }
        }

        public RadarCloudFrame TakeFrame()
        {
            Adt7880PointCloudReceiver receiver = _receiver;
            return receiver == null ? null : receiver.TakeFrame();
        }

        public bool IsStreaming { get { lock (_gate) return _streaming; } }

        /// <summary>空闲界面显式启动实时点云；不创建 take，不写文件。</summary>
        public bool StartRealtime(string serialPort, int baudRate, out string error)
        {
            error = null;
            lock (_gate)
            {
                if (_streaming) return true;
            }
            if (_receiver == null)
            {
                error = "UDP 5001 监听尚未启动，请检查网卡 192.168.221.100/24";
                SetStatus("实时预览启动失败：" + error);
                return false;
            }
            if (string.IsNullOrWhiteSpace(serialPort))
            {
                error = "请选择 ADT7880 控制串口（通常为 CP210x COM3）";
                SetStatus("实时预览启动失败：" + error);
                return false;
            }

            SerialControl serial = new SerialControl(_log);
            if (!serial.TryOpen(serialPort, baudRate, out error))
            {
                serial.Dispose();
                SetStatus("实时预览启动失败：" + error);
                return false;
            }
            try
            {
                if (!serial.SendStop()) throw new InvalidOperationException("无法发送 Stop D001");
                SetStatus("实时预览：已发 Stop D001，正在排空旧会话");
                Thread.Sleep(750);
                if (!serial.SendStart()) throw new InvalidOperationException("无法发送 Start D000");
                lock (_gate)
                {
                    _serial = serial;
                    _streaming = true;
                    _status = "实时预览：已发 Start D000，等待 LVDS READY / 完整点云";
                }
                _log("ADT7880 实时预览已启动：" + serialPort + "，等待 LVDS READY 和点云");
                return true;
            }
            catch (Exception ex)
            {
                error = ex.Message;
                try { serial.SendStop(); } catch { }
                serial.Dispose();
                SetStatus("实时预览启动失败：" + error);
                return false;
            }
        }

        public void StopRealtime() { StopRealtime(true); }

        private void StopRealtime(bool sendStop)
        {
            SerialControl serial;
            lock (_gate)
            {
                serial = _serial;
                _serial = null;
                _streaming = false;
            }
            if (serial != null)
            {
                if (sendStop) try { serial.SendStop(); } catch { }
                try { serial.Dispose(); } catch { }
                _log("ADT7880 实时预览已停止");
            }
        }

        public void Snapshot(out double fps, out long packets, out string status)
        {
            SerialControl serial;
            lock (_gate) serial = _serial;
            if (serial != null)
            {
                List<string> lines = serial.ReadAvailableLines();
                foreach (string line in lines)
                {
                    _log("UART RX " + line);
                    if (line.IndexOf("LVDS READY", StringComparison.OrdinalIgnoreCase) >= 0)
                        SetStatus("实时预览：LVDS READY，等待完整点云");
                }
            }
            Adt7880PointCloudReceiver receiver = _receiver;
            if (receiver == null)
            {
                fps = 0; packets = 0;
                lock (_gate) status = _status;
                return;
            }
            bool online; long frames, missing, bad; string detail;
            receiver.Snapshot(out online, out fps, out frames, out missing, out bad, out detail);
            packets = frames;
            string controlStatus;
            bool streaming;
            lock (_gate) { controlStatus = _status; streaming = _streaming; }
            status = (streaming ? controlStatus + "；" : "") + detail +
                "，帧 " + frames + "，缺 " + missing + "，坏 " + bad;
        }

        public void Stop() { StopResources(true); }

        private void StopResources(bool sendStop)
        {
            StopRealtime(sendStop);
            Adt7880PointCloudReceiver receiver = _receiver; _receiver = null;
            if (receiver != null) try { receiver.Dispose(); } catch { }
            lock (_gate) if (_status.IndexOf("失败", StringComparison.Ordinal) < 0) _status = "未启动";
        }

        private void SetStatus(string value) { lock (_gate) _status = value; }
        public void Dispose() { Stop(); }
    }
}
