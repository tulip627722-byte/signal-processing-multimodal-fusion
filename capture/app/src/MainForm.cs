using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Windows.Forms;

namespace Acquire
{
    internal sealed class MainForm : Form
    {
        private ComboBox _cameraBox, _radarMode, _radarSerial, _lidarMode;
        private Button _refreshButton, _refreshRadarSerialButton, _radarLiveButton, _browseButton, _startButton, _stopButton, _alignButton, _installationButton;
        private Label _cameraInfo, _stateLabel, _detailLabel;
        private CheckBox _radarEnabled, _lidarEnabled, _saveCloud, _soundEnabled;
        private TextBox _localIp, _boardIp, _lidarCode, _labelBox, _outputBox, _logBox;
        private NumericUpDown _localPort, _delayBox, _durationBox, _depthMin, _depthMax;
        private ProgressBar _progress;
        private ToolStripStatusLabel _radarStatus, _cameraStatus, _lidarStatus, _remainStatus;
        private ColorPreviewControl _colorPreview;
        private DepthPreviewControl _depthPreview;
        private RadarPreviewControl _radarPreview;
        private PointCloudPreviewControl _lidarPreview;
        private System.Windows.Forms.Timer _timer;
        private SessionController _controller;
        private IdleCameraPreview _idleCameraPreview;
        private IdleLidarPreview _idleLidarPreview;
        private IdleRadarPreview _idleRadarPreview;
        private List<CameraOption> _cameras = new List<CameraOption>();
        private readonly bool _demoMode;
        private bool _closing, _wasBusy, _alignRunning, _probingCameras;
        private string _lastShownError = "";
        private CalibrationInstallationConfig _installation;

        public MainForm() : this(false) { }

        public MainForm(bool demoMode)
        {
            _demoMode = demoMode;
            _installation = CalibrationInstallationConfig.Load();
            BuildUi();
            _controller = new SessionController();
            _controller.Log += AppendLog;
            _idleCameraPreview = new IdleCameraPreview(AppendLog);
            _idleLidarPreview = new IdleLidarPreview(AppendLog);
            _idleRadarPreview = new IdleRadarPreview(AppendLog);
            _cameraInfo.Text = "正在探测相机…";
            Shown += delegate
            {
                BeginInvoke(new Action(ProbeCameras));
                BeginInvoke(new Action(RestartIdleRadarPreview));
                if (!_demoMode) BeginInvoke(new Action(ShowInstallationSettings));
            };
            _timer = new System.Windows.Forms.Timer { Interval = 100 };
            _timer.Tick += delegate { RefreshStatus(); };
            _timer.Start();
            FormClosing += OnFormClosing;
            if (_demoMode) Shown += delegate { BeginInvoke(new Action(StartDemo)); };
            AppendLog("就绪。四路预览与原始数据采集相互独立，预览慢不会阻塞落盘。");
        }

        private void BuildUi()
        {
            Text = "多模态同步采集与可视化平台 - ADT7880 / RGB-D / Livox MID-70";
            AutoScaleMode = AutoScaleMode.Dpi;
            AutoScaleDimensions = new SizeF(96F, 96F);
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(1420, 900);
            MinimumSize = new Size(1180, 760);
            Font = new Font("Microsoft YaHei UI", 9F);
            BackColor = Color.FromArgb(239, 244, 249);

            Panel header = new Panel { Dock = DockStyle.Top, Height = 56, BackColor = Color.FromArgb(13, 55, 100) };
            Label title = new Label { Text = "多模态同步采集与可视化平台", ForeColor = Color.White, Font = new Font("Microsoft YaHei UI", 18F, FontStyle.Bold), AutoSize = true, Location = new Point(18, 8) };
            Label subtitle = new Label { Text = "ADT7880 毫米波雷达  ·  RGB / Depth  ·  Livox MID-70", ForeColor = Color.FromArgb(181, 211, 239), AutoSize = true, Location = new Point(420, 22) };
            Panel badgePanel = new Panel { Dock = DockStyle.Right, Width = 150 };
            Label badge = new Label { Text = _demoMode ? "合成数据演示" : "统一时间基准", ForeColor = Color.White, BackColor = _demoMode ? Color.FromArgb(204, 111, 26) : Color.FromArgb(26, 148, 136), AutoSize = false, TextAlign = ContentAlignment.MiddleCenter, Size = new Size(120, 26), Location = new Point(15, 15) };
            badgePanel.Controls.Add(badge);
            header.Controls.Add(title); header.Controls.Add(subtitle); header.Controls.Add(badgePanel); Controls.Add(header);

            Panel config = new Panel { Dock = DockStyle.Top, Height = 150, Padding = new Padding(12, 8, 12, 4), BackColor = Color.White };
            Controls.Add(config);
            config.Controls.Add(MakeLabel("相机", 12, 11, 38));
            _cameraBox = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Bounds = new Rectangle(52, 7, 340, 25) };
            _cameraBox.SelectedIndexChanged += delegate { ShowCameraDetail(); RestartIdleCameraPreview(); }; config.Controls.Add(_cameraBox);
            _refreshButton = new Button { Text = "重新探测", Bounds = new Rectangle(398, 6, 82, 27) };
            _refreshButton.Click += delegate { ProbeCameras(); }; config.Controls.Add(_refreshButton);
            _cameraInfo = new Label { Bounds = new Rectangle(490, 11, 500, 20), ForeColor = Color.FromArgb(83, 99, 113) }; config.Controls.Add(_cameraInfo);

            _radarEnabled = new CheckBox { Text = "ADT7880", Checked = true, Bounds = new Rectangle(12, 41, 88, 24) };
            _radarEnabled.CheckedChanged += delegate { RestartIdleRadarPreview(); }; config.Controls.Add(_radarEnabled);
            _radarMode = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Bounds = new Rectangle(104, 40, 240, 25) };
            _radarMode.Items.AddRange(new object[] { "ADT7880 SDK 实时点云", "FPGA 诊断模式（DDR 批量回传）" });
            _radarMode.SelectedIndex = 0;
            _radarMode.SelectedIndexChanged += delegate { UpdateRadarModeUi(); RestartIdleRadarPreview(); };
            config.Controls.Add(_radarMode);
            _localIp = new TextBox { Text = RadarNetwork.SdkListenIp, Bounds = new Rectangle(350, 40, 106, 25), ReadOnly = true }; config.Controls.Add(_localIp);
            _localPort = Number(1, 65535, 5001, 462, 40, 64); config.Controls.Add(_localPort);
            _boardIp = new TextBox { Text = RadarNetwork.SdkBoardIp, Bounds = new Rectangle(532, 40, 116, 25), ReadOnly = true }; config.Controls.Add(_boardIp);

            _lidarEnabled = new CheckBox { Text = "Livox MID-70", Checked = false, Bounds = new Rectangle(660, 41, 110, 24) };
            _lidarEnabled.CheckedChanged += delegate { RestartIdleLidarPreview(); }; config.Controls.Add(_lidarEnabled);
            _lidarMode = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Bounds = new Rectangle(772, 40, 138, 25) };
            _lidarMode.Items.AddRange(new object[] { "模拟点云（无硬件）", "MID-70 真机" }); _lidarMode.SelectedIndex = 0;
            _lidarMode.SelectedIndexChanged += delegate { _lidarCode.Enabled = _lidarMode.SelectedIndex == 1; RestartIdleLidarPreview(); }; config.Controls.Add(_lidarMode);
            _lidarCode = new TextBox { Bounds = new Rectangle(916, 40, 134, 25), Text = "", Enabled = false }; config.Controls.Add(_lidarCode);
            _lidarCode.Leave += delegate { RestartIdleLidarPreview(); };

            config.Controls.Add(MakeLabel("延迟", 12, 77, 34)); _delayBox = Number(0, 60, 3, 50, 73, 52); config.Controls.Add(_delayBox);
            config.Controls.Add(MakeLabel("s   时长", 106, 77, 55)); _durationBox = Number(1, 600, 20, 162, 73, 60); config.Controls.Add(_durationBox);
            config.Controls.Add(MakeLabel("s   标签", 226, 77, 55)); _labelBox = new TextBox { Bounds = new Rectangle(282, 73, 126, 25), Text = "室内2米" }; config.Controls.Add(_labelBox);
            config.Controls.Add(MakeLabel("输出", 416, 77, 34)); _outputBox = new TextBox { Bounds = new Rectangle(452, 73, 420, 25), Text = DefaultTakeRoot() }; config.Controls.Add(_outputBox);
            _browseButton = new Button { Text = "浏览…", Bounds = new Rectangle(878, 72, 64, 27) }; _browseButton.Click += BrowseOutput; config.Controls.Add(_browseButton);
            _saveCloud = new CheckBox { Text = "保存相机派生点云", Bounds = new Rectangle(12, 108, 145, 24) }; config.Controls.Add(_saveCloud);
            _soundEnabled = new CheckBox { Text = "采集提示音", Checked = true, Bounds = new Rectangle(162, 108, 105, 24) }; config.Controls.Add(_soundEnabled);
            config.Controls.Add(MakeLabel("深度显示", 282, 111, 60));
            _depthMin = DecimalNumber(0.1M, 20, 0.5M, 344, 107, 58); _depthMax = DecimalNumber(0.2M, 50, 7.0M, 434, 107, 58);
            config.Controls.Add(_depthMin); config.Controls.Add(MakeLabel("—", 408, 111, 20)); config.Controls.Add(_depthMax); config.Controls.Add(MakeLabel("m", 496, 111, 20));
            _installationButton = new Button { Text = "安装位置…", Bounds = new Rectangle(530, 106, 105, 28) };
            _installationButton.Click += delegate { ShowInstallationSettings(); }; config.Controls.Add(_installationButton);
            config.Controls.Add(MakeLabel("雷达串口", 650, 111, 60));
            _radarSerial = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Bounds = new Rectangle(712, 107, 170, 25) };
            config.Controls.Add(_radarSerial);
            _refreshRadarSerialButton = new Button { Text = "刷新", Bounds = new Rectangle(888, 106, 54, 27) };
            _refreshRadarSerialButton.Click += delegate { RefreshRadarSerials(); }; config.Controls.Add(_refreshRadarSerialButton);
            RefreshRadarSerials();

            _startButton = new Button { Text = "开始同步采集", Bounds = new Rectangle(1010, 10, 180, 38), BackColor = Color.FromArgb(22, 125, 116), ForeColor = Color.White, FlatStyle = FlatStyle.Flat, Font = new Font(Font, FontStyle.Bold) };
            _startButton.Click += delegate { StartCapture(false); }; config.Controls.Add(_startButton);
            _radarLiveButton = new Button { Text = "启动雷达实时预览", Bounds = new Rectangle(1010, 57, 180, 30) };
            _radarLiveButton.Click += delegate { ToggleRadarLivePreview(); }; config.Controls.Add(_radarLiveButton);
            _stopButton = new Button { Text = "停止并落盘", Bounds = new Rectangle(1198, 10, 180, 38), Enabled = false };
            _stopButton.Click += delegate { _controller.Stop(); }; config.Controls.Add(_stopButton);
            _alignButton = new Button { Text = "对齐未处理采集", Bounds = new Rectangle(1198, 57, 180, 30) };
            _alignButton.Click += delegate { StartAlign(); }; config.Controls.Add(_alignButton);
            _stateLabel = new Label { Text = "空闲", Font = new Font(Font.FontFamily, 12F, FontStyle.Bold), Bounds = new Rectangle(1010, 98, 95, 28) }; config.Controls.Add(_stateLabel);
            _detailLabel = new Label { Text = "等待采集", Bounds = new Rectangle(1110, 102, 268, 22), ForeColor = Color.FromArgb(83, 99, 113) }; config.Controls.Add(_detailLabel);
            _progress = new ProgressBar { Bounds = new Rectangle(1010, 128, 368, 10), Maximum = 100 }; config.Controls.Add(_progress);

            UpdateRadarModeUi();

            TableLayoutPanel previews = new TableLayoutPanel { Dock = DockStyle.None, Bounds = new Rectangle(0, 206, ClientSize.Width, ClientSize.Height - 312), Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right, Padding = new Padding(12, 8, 12, 5), BackColor = Color.FromArgb(226, 234, 242), ColumnCount = 2, RowCount = 2 };
            previews.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50)); previews.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
            previews.RowStyles.Add(new RowStyle(SizeType.Percent, 50)); previews.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
            _colorPreview = new ColorPreviewControl { Dock = DockStyle.Fill, Margin = new Padding(0, 0, 4, 4) };
            _depthPreview = new DepthPreviewControl { Dock = DockStyle.Fill, Margin = new Padding(4, 0, 0, 4) };
            _radarPreview = new RadarPreviewControl { Dock = DockStyle.Fill, Margin = new Padding(0, 4, 4, 0) };
            _lidarPreview = new PointCloudPreviewControl { Dock = DockStyle.Fill, Margin = new Padding(4, 4, 0, 0) };
            previews.Controls.Add(_colorPreview, 0, 0); previews.Controls.Add(_depthPreview, 1, 0); previews.Controls.Add(_radarPreview, 0, 1); previews.Controls.Add(_lidarPreview, 1, 1); Controls.Add(previews);

            Panel logPanel = new Panel { Dock = DockStyle.Bottom, Height = 84, Padding = new Padding(12, 3, 12, 3), BackColor = Color.White };
            _logBox = new TextBox { Multiline = true, ScrollBars = ScrollBars.Vertical, ReadOnly = true, Dock = DockStyle.Fill, Font = new Font("Consolas", 8.5F), BackColor = Color.FromArgb(248, 250, 252) };
            logPanel.Controls.Add(_logBox); Controls.Add(logPanel);
            StatusStrip status = new StatusStrip();
            _radarStatus = new ToolStripStatusLabel("毫米波 -") { BorderSides = ToolStripStatusLabelBorderSides.Right };
            _cameraStatus = new ToolStripStatusLabel("RGB-D -") { BorderSides = ToolStripStatusLabelBorderSides.Right };
            _lidarStatus = new ToolStripStatusLabel("MID-70 -") { BorderSides = ToolStripStatusLabelBorderSides.Right };
            _remainStatus = new ToolStripStatusLabel("剩余 -");
            status.Items.Add(_radarStatus); status.Items.Add(_cameraStatus); status.Items.Add(_lidarStatus); status.Items.Add(new ToolStripStatusLabel { Spring = true }); status.Items.Add(_remainStatus); Controls.Add(status);
        }

        private static Label MakeLabel(string text, int x, int y, int width) { return new Label { Text = text, Bounds = new Rectangle(x, y, width, 20) }; }
        private static NumericUpDown Number(decimal min, decimal max, decimal value, int x, int y, int width) { return new NumericUpDown { Minimum = min, Maximum = max, Value = value, Bounds = new Rectangle(x, y, width, 25) }; }
        private static NumericUpDown DecimalNumber(decimal min, decimal max, decimal value, int x, int y, int width) { return new NumericUpDown { Minimum = min, Maximum = max, Value = value, Increment = 0.1M, DecimalPlaces = 1, Bounds = new Rectangle(x, y, width, 25) }; }

        private void BrowseOutput(object sender, EventArgs e)
        {
            using (FolderBrowserDialog dialog = new FolderBrowserDialog())
            {
                dialog.Description = "选择 take 输出目录"; if (Directory.Exists(_outputBox.Text)) dialog.SelectedPath = _outputBox.Text;
                if (dialog.ShowDialog(this) == DialogResult.OK) _outputBox.Text = dialog.SelectedPath;
            }
        }

        private void ShowInstallationSettings()
        {
            if (_controller != null && _controller.IsBusy) return;
            CalibrationInstallationConfig edited = _installation.Clone();
            if (!CalibrationInstallationDialog.ShowDialog(this, edited)) return;
            _installation = edited;
            AppendLog("安装位置已保存：LiDAR [" + FormatVector(_installation.LidarOriginInRadarM) + "] m；MATLAB 将自动读取 " + CalibrationInstallationConfig.SharedPath);
        }

        private static string FormatVector(double[] value)
        {
            return value == null || value.Length < 3 ? "?" :
                value[0].ToString("+0.0000;-0.0000", System.Globalization.CultureInfo.InvariantCulture) + ", " +
                value[1].ToString("+0.0000;-0.0000", System.Globalization.CultureInfo.InvariantCulture) + ", " +
                value[2].ToString("+0.0000;-0.0000", System.Globalization.CultureInfo.InvariantCulture);
        }

        private static string DefaultTakeRoot()
        {
            string exeDir = AppDomain.CurrentDomain.BaseDirectory.TrimEnd(Path.DirectorySeparatorChar);
            try { DirectoryInfo bin = new DirectoryInfo(exeDir); if (bin.Parent != null && bin.Name.Equals("bin", StringComparison.OrdinalIgnoreCase) && bin.Parent.Parent != null) return Path.Combine(bin.Parent.Parent.FullName, "takes"); } catch { }
            return Path.Combine(exeDir, "takes");
        }

        private void ProbeCameras()
        {
            _probingCameras = true;
            if (_idleCameraPreview != null) _idleCameraPreview.Stop();
            _refreshButton.Enabled = false;
            try
            {
                _cameras = CameraProbe.Probe(AppendLog); _cameraBox.Items.Clear(); int preferred = -1, synthetic = -1, first = -1;
                for (int i = 0; i < _cameras.Count; i++)
                {
                    CameraOption option = _cameras[i]; _cameraBox.Items.Add(option);
                    if (option.Available && first < 0) first = i;
                    if (option.Available && option.Kind == CameraKind.Null) synthetic = i;
                    if (option.Available && (option.Kind == CameraKind.RealSense || option.Kind == CameraKind.OpenNi2) && preferred < 0) preferred = i;
                }
                int selected = _demoMode && synthetic >= 0 ? synthetic : (preferred >= 0 ? preferred : first); if (selected >= 0) _cameraBox.SelectedIndex = selected;
                _cameraInfo.Text = CameraProbe.Summarize(_cameras);
            }
            catch (Exception ex) { AppendLog("相机探测异常：" + ex.Message); }
            finally
            {
                _refreshButton.Enabled = true;
                _probingCameras = false;
                RestartIdleCameraPreview();
            }
        }

        private void ShowCameraDetail()
        {
            CameraOption option = _cameraBox.SelectedItem as CameraOption; if (option == null) return;
            _cameraInfo.Text = option.Display + "  |  " + option.Reason + (option.Kind == CameraKind.Null ? "  【合成画面】" : "");
            _cameraInfo.ForeColor = option.Kind == CameraKind.Null ? Color.FromArgb(187, 91, 15) : Color.FromArgb(83, 99, 113);
        }

        private void RestartIdleCameraPreview()
        {
            if (_closing || _probingCameras || _demoMode || _idleCameraPreview == null || _controller == null || _controller.IsBusy) return;
            CameraOption option = _cameraBox.SelectedItem as CameraOption;
            _idleCameraPreview.Start(option);
        }

        private void RestartIdleLidarPreview()
        {
            if (_idleLidarPreview == null) return;
            _idleLidarPreview.Stop();
            if (_closing || _demoMode || _controller == null || _controller.IsBusy) return;
            if (_lidarEnabled.Checked && _lidarMode.SelectedIndex == 1)
                _idleLidarPreview.Start(_lidarCode.Text.Trim());
        }

        private void UpdateRadarModeUi()
        {
            if (_radarMode == null || _localIp == null) return;
            bool fpgaMode = _radarMode.SelectedIndex == 1;
            _localIp.Enabled = false;
            _localPort.Enabled = false;
            _boardIp.Enabled = false;
            if (_radarMode.SelectedIndex == 0)
            {
                _localIp.Text = RadarNetwork.SdkListenIp; _localPort.Value = RadarNetwork.SdkPort; _boardIp.Text = RadarNetwork.SdkBoardIp;
            }
            else
            {
                _localIp.Text = RadarNetwork.FpgaHostIp; _localPort.Value = RadarNetwork.FpgaPort; _boardIp.Text = RadarNetwork.FpgaBoardIp;
            }
            if (_durationBox != null) _durationBox.Enabled = !fpgaMode;
        }

        private void RefreshRadarSerials()
        {
            if (_radarSerial == null) return;
            string selected = _radarSerial.SelectedItem == null ? "" : _radarSerial.SelectedItem.ToString();
            _radarSerial.Items.Clear();
            List<PortCandidate> ports = SerialControl.ListPorts();
            int preferred = -1;
            for (int i = 0; i < ports.Count; i++)
            {
                _radarSerial.Items.Add(ports[i]);
                string text = ports[i].ToString();
                if (text.StartsWith(selected, StringComparison.OrdinalIgnoreCase)) preferred = i;
                if (preferred < 0 && text.IndexOf("CP210", StringComparison.OrdinalIgnoreCase) >= 0) preferred = i;
                if (preferred < 0 && ports[i].Name.Equals("COM3", StringComparison.OrdinalIgnoreCase)) preferred = i;
            }
            if (_radarSerial.Items.Count > 0) _radarSerial.SelectedIndex = preferred >= 0 ? preferred : 0;
        }

        private void RestartIdleRadarPreview()
        {
            if (_idleRadarPreview == null) return;
            _idleRadarPreview.Stop();
            if (_closing || _demoMode || _controller == null || _controller.IsBusy || !_radarEnabled.Checked) return;
            // 开发固件一开 Start 就会先采满 DDR；空闲界面只在实时流模式主动预览。
            if (_radarMode.SelectedIndex == 0)
                _idleRadarPreview.Start(_localIp.Text.Trim(), (int)_localPort.Value, _boardIp.Text.Trim());
        }

        private void ToggleRadarLivePreview()
        {
            if (_idleRadarPreview == null || _controller == null || _controller.IsBusy) return;
            if (_idleRadarPreview.IsStreaming)
            {
                _idleRadarPreview.StopRealtime();
                _radarLiveButton.Text = "启动雷达实时预览";
                return;
            }
            PortCandidate selected = _radarSerial == null ? null : _radarSerial.SelectedItem as PortCandidate;
            string error = selected == null ? "请选择 ADT7880 控制串口（通常为 CP210x COM3）" : null;
            if (selected == null || !_idleRadarPreview.StartRealtime(selected.Name, 115200, out error))
            {
                MessageBox.Show(this, string.IsNullOrEmpty(error) ? "无法启动雷达实时预览" : error,
                    "实时预览启动失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
            _radarLiveButton.Text = "停止雷达实时预览";
        }

        private void StartDemo() { _delayBox.Value = 0; _durationBox.Value = 600; _soundEnabled.Checked = false; _labelBox.Text = "multiview-demo"; _lidarEnabled.Checked = true; _lidarMode.SelectedIndex = 0; StartCapture(true); }

        private void StartCapture(bool demo)
        {
            if (_controller.IsBusy) return;
            bool sdkModeSelected = !demo && _radarMode.SelectedIndex == 0;
            bool sdkPointCloudMode = sdkModeSelected && _radarEnabled.Checked;
            bool fpgaDevelopmentMode = !demo && _radarEnabled.Checked && _radarMode.SelectedIndex == 1;
            CameraOption option = _cameraBox.SelectedItem as CameraOption;
            if (demo && (option == null || !option.Available)) return;
            bool frameAlignment = !demo && _radarEnabled.Checked && _radarMode.SelectedIndex == 0 &&
                _lidarEnabled.Checked && _lidarMode.SelectedIndex == 1 && option != null && option.Available &&
                option.Kind != CameraKind.Null && option.HasDepth;
            if (sdkModeSelected)
            {
                List<string> alignmentErrors = new List<string>();
                if (!_radarEnabled.Checked) alignmentErrors.Add("未启用 ADT7880 毫米波雷达");
                if (option == null || !option.Available || option.Kind == CameraKind.Null) alignmentErrors.Add("未选择可用 RGB-D 相机");
                else
                {
                    if (!option.HasColor) alignmentErrors.Add("所选相机没有彩色流");
                    if (!option.HasDepth) alignmentErrors.Add("所选相机没有深度流");
                }
                if (!_lidarEnabled.Checked || _lidarMode.SelectedIndex != 1) alignmentErrors.Add("LiDAR 必须选择 MID-70 真机");
                if (_radarSerial == null || !(_radarSerial.SelectedItem is PortCandidate)) alignmentErrors.Add("未选择 ADT7880 控制串口");
                if (alignmentErrors.Count > 0)
                {
                    MessageBox.Show(this, "ADT7880 SDK 三传感器采集不能启动：\r\n\r\n• " + string.Join("\r\n• ", alignmentErrors.ToArray()) +
                        "\r\n\r\n请同时启用 ADT7880 SDK、MID-70 真机和带彩色/深度流的 RGB-D 相机。", "传感器未就绪", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                    return;
                }
            }

            CameraOption sessionCamera = option;
            List<string> warnings = new List<string>();
            if (!demo)
            {
                if (option == null || !option.Available || option.Kind == CameraKind.Null)
                {
                    warnings.Add("RGB-D 相机未连接或不可用（本次跳过相机）");
                    sessionCamera = null;
                }
                if (!_radarEnabled.Checked) warnings.Add("ADT7880 毫米波雷达未启用");
                if (!_lidarEnabled.Checked) warnings.Add("Livox MID-70 未启用");
                else if (_lidarMode.SelectedIndex != 1) warnings.Add("Livox 当前为模拟点云，不是真实 MID-70");

                if (warnings.Count > 0)
                {
                    string message = "检测到以下传感器未就绪：\r\n\r\n• " +
                        string.Join("\r\n• ", warnings.ToArray()) +
                        "\r\n\r\n仍可继续采集，其余可用传感器会正常记录。是否继续？";
                    if (MessageBox.Show(this, message, "部分传感器不可用", MessageBoxButtons.YesNo,
                        MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.Yes) return;
                }
            }
            int port = demo ? FindFreeUdpPort() : (int)_localPort.Value;
            SessionOptions session = new SessionOptions
            {
                OutputRoot = _outputBox.Text.Trim(), Label = _labelBox.Text.Trim(), DelaySeconds = (int)_delayBox.Value, DurationSeconds = (int)_durationBox.Value,
                RadarEnabled = _radarEnabled.Checked, RadarSynthetic = demo, RadarSdkPointCloudMode = sdkPointCloudMode, RadarFpgaDevelopmentMode = fpgaDevelopmentMode, LocalIp = demo ? "127.0.0.1" : _localIp.Text.Trim(), LocalPort = port, BoardIp = demo ? "" : _boardIp.Text.Trim(),
                SerialPortName = !demo && _radarSerial != null && _radarSerial.SelectedItem is PortCandidate ? ((PortCandidate)_radarSerial.SelectedItem).Name : "",
                Camera = sessionCamera, SaveCloud = _saveCloud.Checked, SoundCues = _soundEnabled.Checked, SelfTest = demo && sessionCamera != null && sessionCamera.Kind == CameraKind.Null,
                LidarEnabled = _lidarEnabled.Checked, LidarSynthetic = _lidarMode.SelectedIndex == 0, LidarBroadcastCode = _lidarCode.Text.Trim()
                , CalibrationInstallation = _installation.Clone(), FrameAlignmentEnabled = frameAlignment
            };
            if (_idleCameraPreview != null) _idleCameraPreview.Stop();
            if (_idleLidarPreview != null) _idleLidarPreview.Stop();
            if (_idleRadarPreview != null) _idleRadarPreview.Stop();
            try { _controller.Start(session); }
            catch (Exception ex)
            {
                if (!demo) MessageBox.Show(this, ex.Message, "启动失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
                AppendLog("启动失败：" + ex.Message);
                RestartIdleCameraPreview();
                RestartIdleLidarPreview();
                RestartIdleRadarPreview();
            }
        }

        private static int FindFreeUdpPort() { using (UdpClient probe = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0))) return ((IPEndPoint)probe.Client.LocalEndPoint).Port; }

        private void RefreshStatus()
        {
            if (_closing) return;
            SessionSnapshot s = _controller.Snapshot();
            double displayedColorFps = s.ColorFps;
            double displayedDepthFps = s.DepthFps;
            string idlePreviewStatus = "";
            CameraPreviewFrame camera = _controller.TakeCameraPreview();
            if (s.State == SessionState.Idle && _idleCameraPreview != null)
            {
                camera = _idleCameraPreview.TakeFrame() ?? camera;
                _idleCameraPreview.Snapshot(out displayedColorFps, out displayedDepthFps, out idlePreviewStatus);
            }
            if (camera != null) { _colorPreview.SetFrame(camera, displayedColorFps); _depthPreview.MinMeters = (double)_depthMin.Value; _depthPreview.MaxMeters = (double)_depthMax.Value; _depthPreview.SetFrame(camera, displayedDepthFps); }
            RadarCloudFrame pcRadarCloud = _controller.TakeRadarPointCloudPreview();
            double idleRadarFps = 0;
            long idleRadarPackets = 0;
            string idleRadarStatus = "";
            if (s.State == SessionState.Idle && _idleRadarPreview != null)
            {
                RadarCloudFrame idleCloud = _idleRadarPreview.TakeFrame();
                if (idleCloud != null) pcRadarCloud = idleCloud;
                _idleRadarPreview.Snapshot(out idleRadarFps, out idleRadarPackets, out idleRadarStatus);
            }
            RadarPreviewFrame radar = _controller.TakeRadarPreview();
            bool usingFpgaDevelopment = !_demoMode && _radarMode.SelectedIndex == 1;
            if (pcRadarCloud != null)
                _radarPreview.SetPointCloud(pcRadarCloud, s.RadarFps, "PC 端 FFT / CFAR / Bartlett / 聚类");
            else if (radar != null)
                _radarPreview.SetFrame(radar, s.RadarFps);
            double displayedLidarRate = s.LidarFps;
            long displayedLidarPoints = s.LidarPoints;
            string displayedLidarStatus = s.LidarHealth;
            LidarBatch lidar = _controller.TakeLidarPreview();
            if (s.State == SessionState.Idle && _idleLidarPreview != null)
            {
                lidar = _idleLidarPreview.TakeBatch() ?? lidar;
                _idleLidarPreview.Snapshot(out displayedLidarRate, out displayedLidarPoints, out displayedLidarStatus);
            }
            if (lidar != null) _lidarPreview.SetBatch(lidar, displayedLidarRate, displayedLidarStatus);
            switch (s.State)
            {
                case SessionState.Countdown: _stateLabel.Text = "倒计时 " + s.CountdownRemaining + " s"; _stateLabel.ForeColor = Color.DarkOrange; break;
                case SessionState.Recording: _stateLabel.Text = "同步记录中"; _stateLabel.ForeColor = Color.FromArgb(190, 45, 45); break;
                case SessionState.Saving: _stateLabel.Text = "正在落盘"; _stateLabel.ForeColor = Color.RoyalBlue; break;
                default: _stateLabel.Text = "空闲"; _stateLabel.ForeColor = Color.FromArgb(45, 55, 65); break;
            }
            bool idle = s.State == SessionState.Idle;
            if (_wasBusy && idle && !string.IsNullOrEmpty(s.Error) && s.Error != _lastShownError && !_demoMode) { _lastShownError = s.Error; MessageBox.Show(this, FriendlyError(s.Error), "采集失败", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            if (_wasBusy && idle) { RestartIdleCameraPreview(); RestartIdleLidarPreview(); RestartIdleRadarPreview(); }
            _wasBusy = !idle; SetEditingEnabled(idle);
            if (idle && _radarLiveButton != null)
                _radarLiveButton.Text = _idleRadarPreview != null && _idleRadarPreview.IsStreaming ? "停止雷达实时预览" : "启动雷达实时预览";
            if (s.State == SessionState.Recording) { _progress.Style = usingFpgaDevelopment ? ProgressBarStyle.Marquee : ProgressBarStyle.Continuous; if (!usingFpgaDevelopment) _progress.Value = Math.Min(100, (int)(s.ElapsedSeconds * 100 / Math.Max(1, (double)_durationBox.Value))); _detailLabel.Text = s.ElapsedSeconds.ToString("0.0") + " s  |  " + (usingFpgaDevelopment ? s.Message : "预览 " + s.PreviewLatencyMs.ToString("0") + " ms  |  覆盖 " + s.PreviewDropped); }
            else { _progress.Style = ProgressBarStyle.Continuous; _progress.Value = 0; _detailLabel.Text = idle && !string.IsNullOrEmpty(idlePreviewStatus) ? idlePreviewStatus : (string.IsNullOrEmpty(s.Error) ? s.Message : "错误：" + FriendlyErrorTitle(s.Error)); }
            _radarStatus.Text = "毫米波实时点云 / FPGA " + (idle ? idleRadarFps : s.RadarFps).ToString("0.0") + " FPS  帧 " + s.RadarFrames + "  包 " + s.RadarPackets + "  丢 " + s.RadarMissing + (s.RadarRestarts > 0 ? "  恢复 " + s.RadarRestarts : "") + (!idle && !string.IsNullOrEmpty(s.RadarHealth) ? "  " + s.RadarHealth : "") + (idle && !string.IsNullOrEmpty(idleRadarStatus) ? "  " + idleRadarStatus : "");
            _cameraStatus.Text = "RGB " + displayedColorFps.ToString("0.0") + " / Depth " + displayedDepthFps.ToString("0.0") + " FPS" + (idle ? "  预览" : "");
            _lidarStatus.Text = "MID-70 " + displayedLidarStatus + "  " + displayedLidarRate.ToString("0.0") + " 包/s  " + displayedLidarPoints.ToString("N0") + " 点";
            _remainStatus.Text = s.State == SessionState.Recording ? (usingFpgaDevelopment ? "等待 FPGA 完整回传" : "剩余 " + s.RemainingSeconds.ToString("0.0") + " s") : ShortPath(s.TakeDirectory);
        }

        private void SetEditingEnabled(bool enabled)
        {
            _startButton.Enabled = enabled; _stopButton.Enabled = !enabled; _radarLiveButton.Enabled = enabled && _radarEnabled.Checked && _radarMode.SelectedIndex == 0; _cameraBox.Enabled = enabled; _refreshButton.Enabled = enabled; _radarEnabled.Enabled = enabled; _radarMode.Enabled = enabled; _radarSerial.Enabled = enabled; _refreshRadarSerialButton.Enabled = enabled; _lidarEnabled.Enabled = enabled; _lidarMode.Enabled = enabled;
            _lidarCode.Enabled = enabled && _lidarMode.SelectedIndex == 1; _localIp.Enabled = false; _localPort.Enabled = false; _boardIp.Enabled = false; _delayBox.Enabled = enabled; _durationBox.Enabled = enabled && (_demoMode || _radarMode.SelectedIndex == 0);
            _labelBox.Enabled = enabled; _outputBox.Enabled = enabled; _browseButton.Enabled = enabled; _saveCloud.Enabled = enabled; _soundEnabled.Enabled = enabled;
        }

        private void StartAlign()
        {
            if (_alignRunning || !Directory.Exists(_outputBox.Text.Trim())) return; _alignRunning = true; _alignButton.Enabled = false;
            Thread worker = new Thread(delegate() { try { TakeAligner.AlignAll(_outputBox.Text.Trim(), AppendLog, null, null); } catch (Exception ex) { AppendLog("对齐异常：" + ex.Message); } finally { try { BeginInvoke(new Action(delegate { _alignRunning = false; _alignButton.Enabled = true; })); } catch { } } });
            worker.IsBackground = true; worker.Start();
        }

        private static string FriendlyError(string error) { return FriendlyErrorTitle(error) + "\r\n\r\n详细信息请查看日志。"; }
        private static string FriendlyErrorTitle(string error) { if (string.IsNullOrEmpty(error)) return "采集失败"; string text = error.Replace('\r', ' ').Replace('\n', ' ').Trim(); int sentence = text.IndexOf('。'); if (sentence >= 0) text = text.Substring(0, sentence + 1); return text.Length > 90 ? text.Substring(0, 87) + "..." : text; }
        private static string ShortPath(string path) { return string.IsNullOrEmpty(path) ? "" : Path.GetFileName(path.TrimEnd(Path.DirectorySeparatorChar)); }

        internal void AppendLog(string line)
        {
            if (_closing) return; if (InvokeRequired) { try { BeginInvoke(new Action<string>(AppendLog), line); } catch { } return; }
            if (_logBox.TextLength > 150000) _logBox.Clear(); _logBox.AppendText(line + "\r\n");
        }

        internal void SaveScreenshot(string path)
        {
            string directory = Path.GetDirectoryName(Path.GetFullPath(path));
            if (!Directory.Exists(directory)) Directory.CreateDirectory(directory);
            using (Bitmap image = new Bitmap(ClientSize.Width, ClientSize.Height))
            {
                DrawToBitmap(image, new Rectangle(Point.Empty, ClientSize));
                image.Save(path, System.Drawing.Imaging.ImageFormat.Png);
            }
        }

        private void OnFormClosing(object sender, FormClosingEventArgs e)
        {
            if (_controller != null && _controller.IsBusy && !_demoMode && MessageBox.Show(this, "采集仍在进行，关闭会停止并落盘。继续？", "确认关闭", MessageBoxButtons.YesNo) != DialogResult.Yes) { e.Cancel = true; return; }
            _closing = true; if (_timer != null) _timer.Stop(); if (_idleRadarPreview != null) try { _idleRadarPreview.Dispose(); } catch { } if (_idleLidarPreview != null) try { _idleLidarPreview.Dispose(); } catch { } if (_idleCameraPreview != null) try { _idleCameraPreview.Dispose(); } catch { } if (_controller != null) try { _controller.Dispose(); } catch { }
        }
    }
}
