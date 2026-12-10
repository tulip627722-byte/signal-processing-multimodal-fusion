using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace Acquire
{
    internal sealed class SelfTestOptions
    {
        public int Delay = 1;
        public int Duration = 3;
        public double Fps = 2;
        public double Loss;
        public double DropFrames;
        public string OutRoot;
        public int Packets = 2048;
        public int Payload = 2048;

        public static SelfTestOptions Parse(string[] args)
        {
            SelfTestOptions o = new SelfTestOptions();
            for (int i = 0; i < args.Length; i++)
            {
                string a = args[i];
                switch (a)
                {
                    case "--delay": o.Delay = ParseInt(Next(args, ref i), o.Delay); break;
                    case "--duration": o.Duration = ParseInt(Next(args, ref i), o.Duration); break;
                    case "--fps": o.Fps = ParseDouble(Next(args, ref i), o.Fps); break;
                    case "--loss": o.Loss = ParseDouble(Next(args, ref i), o.Loss); break;
                    case "--drop-frames": o.DropFrames = ParseDouble(Next(args, ref i), o.DropFrames); break;
                    case "--out": o.OutRoot = Next(args, ref i); break;
                    case "--packets": o.Packets = ParseInt(Next(args, ref i), o.Packets); break;
                    case "--payload": o.Payload = ParseInt(Next(args, ref i), o.Payload); break;
                }
            }
            if (o.Delay < 0) o.Delay = 0;
            if (o.Delay > 60) o.Delay = 60;
            if (o.Duration < 1) o.Duration = 1;
            if (o.Duration > 600) o.Duration = 600;
            if (o.Fps <= 0) o.Fps = 2;
            return o;
        }

        internal static string Next(string[] args, ref int i)
        {
            if (i + 1 >= args.Length) return null;
            i++;
            return args[i];
        }

        internal static int ParseInt(string text, int fallback)
        {
            int value;
            return int.TryParse(text, NumberStyles.Integer, CultureInfo.InvariantCulture, out value) ? value : fallback;
        }

        internal static double ParseDouble(string text, double fallback)
        {
            double value;
            return double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value) ? value : fallback;
        }
    }

    /// <summary>
    /// --self-test：无雷达、无真相机也能跑通全链路。
    /// 合成雷达走真实 UDP 回环，相机用 NullSource，会话走真实状态机（含倒计时/自动停止/落盘），
    /// 最后用 TakeValidator 把结构、时间轴、MAT、PNG 位深全部核对一遍。
    /// </summary>
    internal static class SelfTestRunner
    {
        public static int Run(SelfTestOptions options)
        {
            ConsoleIo.Ensure();
            StringBuilder journal = new StringBuilder();
            object journalGate = new object();

            Action<string> log = delegate(string line)
            {
                lock (journalGate) journal.AppendLine(line);
                ConsoleIo.WriteLine(line);
            };

            string root = options.OutRoot;
            if (string.IsNullOrEmpty(root)) root = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "selftest");
            root = Path.GetFullPath(root);
            Directory.CreateDirectory(root);

            string takeDir = null;
            try
            {
                log("=== Acquire --self-test ===");
                log("时间：" + DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"));
                log("exe：" + System.Windows.Forms.Application.ExecutablePath);
                log("输出根目录：" + root);
                log("参数：delay=" + options.Delay + " s，duration=" + options.Duration + " s，fps=" +
                    options.Fps.ToString("0.###") + "，packets/frame=" + options.Packets +
                    "，payload=" + options.Payload + " B，模拟丢包=" + options.Loss.ToString("0.####") +
                    "，整帧丢弃率=" + options.DropFrames.ToString("0.###"));

                log("");
                log("-- 相机探测 --");
                List<CameraOption> cameras = CameraProbe.Probe(log);
                CameraOption synthetic = null;
                foreach (CameraOption option in cameras)
                {
                    log("  " + option.Display + " | 可用=" + option.Available +
                        " | 彩色=" + option.HasColor + " 深度=" + option.HasDepth +
                        " | " + option.Reason);
                    if (option.Kind == CameraKind.Null && synthetic == null) synthetic = option;
                }
                if (synthetic == null)
                {
                    log("FAIL：没有 NullSource，无法进行无硬件自检");
                    return 1;
                }

                int port = FindFreeUdpPort();
                int plannedFrames = (int)Math.Floor(options.Duration * options.Fps);
                if (plannedFrames < 1) plannedFrames = 1;
                log("");
                log("-- 启动合成雷达 --");
                log("  127.0.0.1:" + port + "，" + options.Packets + " 包/帧 × " + options.Payload +
                    " B，" + options.Fps + " fps，计划 " + plannedFrames + " 帧，整帧丢弃率 " + options.DropFrames.ToString("0.####"));

                using (SyntheticRadar radar = new SyntheticRadar("127.0.0.1", port, options.Packets,
                           options.Payload, options.Fps, options.Loss, options.DropFrames, plannedFrames))
                {
                    SessionOptions session = new SessionOptions
                    {
                        OutputRoot = root,
                        Label = "selftest",
                        DelaySeconds = options.Delay,
                        DurationSeconds = options.Duration,
                        RadarEnabled = true,
                        LocalIp = "127.0.0.1",
                        LocalPort = port,
                        BoardIp = "",
                        // 自检的 ADC 来自本进程 SyntheticRadar，不应探测或占用现场真实串口。
                        SerialPortName = "COM255",
                        PacketsPerFrame = options.Packets,
                        PayloadBytes = options.Payload,
                        Camera = synthetic,
                        SelfTest = true,
                        SaveCloud = true,
                        LidarEnabled = true,
                        LidarSynthetic = true,
                        CalibrationInstallation = CalibrationInstallationConfig.Load().Clone()
                    };

                    using (SessionController controller = new SessionController())
                    {
                        controller.Log += log;
                        controller.RecordingStarted += delegate
                        {
                            log("  会话进入 Recording，合成雷达开始发送");
                            radar.Start();
                        };

                        DateTime startedAt = DateTime.UtcNow;
                        controller.Start(session);

                        DateTime deadline = startedAt.AddSeconds(options.Delay + options.Duration + 120);
                        while (controller.IsBusy && DateTime.UtcNow < deadline) Thread.Sleep(100);
                        if (controller.IsBusy)
                        {
                            log("FAIL：会话超时未结束，强制停止");
                            controller.Stop();
                            Thread.Sleep(2000);
                            return 1;
                        }
                        radar.Stop();
                        takeDir = controller.TakeDirectory;
                        log("  合成雷达：发送 " + radar.Sent + " 包，主动丢弃 " + radar.Dropped + " 包");
                    }
                }

                if (string.IsNullOrEmpty(takeDir))
                {
                    log("FAIL：没有生成 take 目录");
                    return 1;
                }

                log("");
                log("-- 校验 take 目录 --");
                log("  " + takeDir);
                TakeValidation validation = TakeValidator.Validate(takeDir, options.Packets, options.Payload,
                    true, options.Delay, options.Duration);
                foreach (string line in validation.Passed) log("  PASS  " + line);
                foreach (string line in validation.Notes) log("  INFO  " + line);
                foreach (string line in validation.Failed) log("  FAIL  " + line);

                SelfTestRunnerCloud.VerifyClouds(log, takeDir, validation);
                VerifyRadarPreview(log, validation);
                VerifyLidar(log, takeDir, validation);
                Adt7880SdkSelfTest.Run(root, log, validation);

                log("");
                log(validation.Ok ? "SELF-TEST PASSED" : "SELF-TEST FAILED（" + validation.Failed.Count + " 项）");

                string reportPath = Path.Combine(takeDir, "selftest-report.txt");
                File.WriteAllText(reportPath, journal.ToString(), new UTF8Encoding(false));
                log("报告：" + reportPath);
                File.WriteAllText(Path.Combine(root, "selftest-report.txt"), journal.ToString(), new UTF8Encoding(false));

                return validation.Ok ? 0 : 1;
            }
            catch (Exception ex)
            {
                log("SELF-TEST ERROR: " + ex);
                ConsoleIo.WriteLine("SELF-TEST ERROR: " + ex.Message);
                try
                {
                    Directory.CreateDirectory(root);
                    File.WriteAllText(Path.Combine(root, "selftest-report.txt"), journal.ToString(), new UTF8Encoding(false));
                }
                catch { }
                return 1;
            }
        }

        private static int FindFreeUdpPort()
        {
            using (UdpClient probe = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
            {
                return ((IPEndPoint)probe.Client.LocalEndPoint).Port;
            }
        }

        private static void VerifyRadarPreview(Action<string> log, TakeValidation validation)
        {
            double[] real = new double[1024];
            double[] imaginary = new double[1024];
            const int expected = 80;
            for (int i = 0; i < real.Length; i++) real[i] = Math.Sin(2 * Math.PI * expected * i / real.Length);
            RadarPreviewProcessor.Fft(real, imaginary);
            int peak = 1;
            double peakValue = 0;
            for (int i = 1; i < real.Length / 2; i++)
            {
                double value = real[i] * real[i] + imaginary[i] * imaginary[i];
                if (value > peakValue) { peakValue = value; peak = i; }
            }
            if (peak == expected) { validation.Pass("实时距离 FFT 已知峰值分箱正确（bin " + peak + "）"); log("  PASS  实时距离 FFT 峰值 bin=" + peak); }
            else { validation.Fail("实时距离 FFT 峰值错误：期望 " + expected + "，实际 " + peak); log("  FAIL  实时距离 FFT 峰值错误"); }

            double expectedResolution = 0.036621826;
            double actualResolution = RadarPreviewProcessor.DistancePerBin;
            validation.Require(Math.Abs(actualResolution - expectedResolution) < 1e-6,
                "实时距离换算使用 60 us 上升沿（" + actualResolution.ToString("0.000000") + " m/bin）");

            double[] spectrum = new double[512];
            spectrum[6] = 1000;
            spectrum[10] = 800;
            spectrum[27] = 400;
            spectrum[26] = 200;
            spectrum[28] = 180;
            int targetPeak = RadarPreviewProcessor.FindTargetPeak(spectrum);
            validation.Require(targetPeak == 27,
                "实时目标峰跳过 0.5 m 内近场杂波并选中约 1 m（bin " + targetPeak + "，" +
                (targetPeak * actualResolution).ToString("0.00") + " m）");
        }

        private static void VerifyLidar(Action<string> log, string takeDir, TakeValidation validation)
        {
            string directory = Path.Combine(takeDir, "lidar");
            string[] files = Directory.Exists(directory) ? Directory.GetFiles(directory, "*.bin") : new string[0];
            if (files.Length == 0) { validation.Fail("lidar 目录没有二进制点云批次"); log("  FAIL  lidar 目录为空"); return; }
            try
            {
                LidarBatch first = LidarBinary.Read(files[0]);
                if (first.Count > 0 && first.Points != null && first.Points.Length == first.Count)
                { validation.Pass("LIVOXBIN_V3 原始点可回读（" + files.Length + " 批，首批 " + first.Count + " 点）"); log("  PASS  LiDAR 二进制回读：" + first.Count + " 点"); }
                else { validation.Fail("LiDAR 二进制回读点数无效"); }

                using (ReplayLidarSource replay = new ReplayLidarSource(directory, delegate { return 123.0; }))
                {
                    replay.Open();
                    LidarBatch replayed = replay.ReadBatch(200);
                    replay.Close();
                    if (replayed != null && replayed.Count == first.Count && Math.Abs(replayed.RelMs - 123.0) < 1e-9)
                    { validation.Pass("LiDAR 回放源读取批次并重建主机时间戳"); log("  PASS  LiDAR 回放源：" + replayed.Count + " 点"); }
                    else validation.Fail("LiDAR 回放源读取结果不一致");
                }
            }
            catch (Exception ex) { validation.Fail("LiDAR 二进制回读失败：" + ex.Message); log("  FAIL  LiDAR 回读：" + ex.Message); }
        }
    }
}
