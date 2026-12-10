using System;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Threading;

namespace Acquire
{
    internal static class Adt7880SdkSelfTest
    {
        private const uint GoodStatus = 0x44344452;

        public static void Run(string outputRoot, Action<string> log, TakeValidation validation)
        {
            string root = Path.Combine(outputRoot, "sdk-protocol-" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff", CultureInfo.InvariantCulture));
            Directory.CreateDirectory(root);
            int port = FreeUdpPort();
            Timebase timebase = Timebase.StartNew();
            TakeWriter take = new TakeWriter(root, "take", timebase);
            using (RealtimePointCloudSink sink = new RealtimePointCloudSink(take, timebase, null, log,
                "127.0.0.1", port, "127.0.0.1"))
            using (UdpClient sender = new UdpClient(AddressFamily.InterNetwork))
            {
                sink.Start();
                Thread.Sleep(100);
                byte[] heartbeat = Packet(uint.MaxValue, 0, 0, 0, new RadarCloudPoint[0], 0);
                sender.Send(heartbeat, heartbeat.Length, new IPEndPoint(IPAddress.Loopback, port));
                sink.ArmFrameSession();
                RadarCloudPoint[] points =
                {
                    new RadarCloudPoint { X=1, Y=2, Z=3, MagnitudeDb=11, RangeMeters=3.741657f,
                        VelocityMetersPerSecond=-0.5f, Cluster=1 },
                    new RadarCloudPoint { X=-1, Y=4, Z=0.25f, MagnitudeDb=22, RangeMeters=4.130678f,
                        VelocityMetersPerSecond=0.75f, Cluster=1 }
                };
                byte[] frame = Packet(7, GoodStatus, 1234, 5678, points, 1);
                sender.Send(frame, frame.Length, new IPEndPoint(IPAddress.Loopback, port));
                DateTime deadline = DateTime.UtcNow.AddSeconds(2);
                while (sink.Snapshot().Frames < 1 && DateTime.UtcNow < deadline) Thread.Sleep(10);
                RealtimePointCloudStats stats = sink.Stop();
                take.WriteAll(null);

                string npy = Path.Combine(take.RadarPointCloudDirectory, "000001.npy");
                bool fileOk = File.Exists(npy) && new FileInfo(npy).Length > 10 + points.Length * 24;
                validation.Require(stats.Frames == 1 && stats.Points == 2,
                    "ADT7880 PDC v2 UDP 完整帧可组装（1 帧 / 2 点）");
                validation.Require(fileOk, "ADT7880 SDK 点云写出 radar/000001.npy");
                validation.Require(File.Exists(Path.Combine(take.Directory, "radar_pointcloud.csv")),
                    "ADT7880 SDK 点云索引已写出");
                validation.Require(File.Exists(Path.Combine(take.Directory, "radar_frames.csv")),
                    "ADT7880 SDK 帧时间索引已写出");
            }
        }

        private static int FreeUdpPort()
        {
            using (UdpClient socket = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
                return ((IPEndPoint)socket.Client.LocalEndPoint).Port;
        }

        private static byte[] Packet(uint sequence, uint status, uint tick, uint stamp,
                                     RadarCloudPoint[] points, uint clusters)
        {
            int count = points == null ? 0 : points.Length;
            byte[] data = new byte[40 + count * 28];
            PutU(data, 0, 0x31434450); PutU(data, 4, 2); PutU(data, 8, sequence);
            PutU(data, 12, status); PutU(data, 16, tick); PutU(data, 20, stamp);
            PutU(data, 24, (uint)count); PutU(data, 28, 0); PutU(data, 32, (uint)count);
            PutU(data, 36, clusters);
            for (int i = 0; i < count; i++)
            {
                int offset = 40 + i * 28;
                PutF(data, offset, points[i].X); PutF(data, offset + 4, points[i].Y);
                PutF(data, offset + 8, points[i].Z); PutF(data, offset + 12, points[i].MagnitudeDb);
                PutF(data, offset + 16, points[i].RangeMeters);
                PutF(data, offset + 20, points[i].VelocityMetersPerSecond);
                PutU(data, offset + 24, points[i].Cluster);
            }
            return data;
        }

        private static void PutU(byte[] data, int offset, uint value)
        {
            byte[] bytes = BitConverter.GetBytes(value);
            Buffer.BlockCopy(bytes, 0, data, offset, 4);
        }

        private static void PutF(byte[] data, int offset, float value)
        {
            byte[] bytes = BitConverter.GetBytes(value);
            Buffer.BlockCopy(bytes, 0, data, offset, 4);
        }
    }
}
