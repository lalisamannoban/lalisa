using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace XYZJog
{
    internal sealed class MainForm : Form
    {
        private static readonly Color Background = Color.FromArgb(16, 24, 37);
        private static readonly Color Surface = Color.FromArgb(25, 37, 55);
        private static readonly Color Ink = Color.FromArgb(238, 244, 251);
        private static readonly Color Muted = Color.FromArgb(166, 187, 207);
        private static readonly Color Accent = Color.FromArgb(111, 228, 208);
        private static readonly Color ErrorColor = Color.FromArgb(255, 161, 157);
        private static readonly Axis[] Axes = { Axis.X, Axis.Y, Axis.Z };

        private readonly ComboBox channel = new ComboBox();
        private readonly ComboBox diagnosticAxis = new ComboBox();
        private readonly NumericUpDown device = new NumericUpDown();
        private readonly Button connect;
        private readonly Button refresh;
        private readonly TextBox driveDistance = new TextBox();
        private readonly TextBox jogSpeed = new TextBox();
        private readonly TextBox motorSpeed = new TextBox();
        private readonly Button diagnose;
        private readonly Button stop;
        private readonly Button stopSpin;
        private readonly Button recover;
        private readonly Label status;
        private readonly RichTextBox log;
        private readonly List<Button> jogButtons = new List<Button>();
        private readonly List<Button> readButtons = new List<Button>();
        private readonly Dictionary<Axis, Label> positions = new Dictionary<Axis, Label>();
        private readonly System.Windows.Forms.Timer keepAlive = new System.Windows.Forms.Timer { Interval = 500 };

        private Fs02Controller controller;
        private CancellationTokenSource cancel;
        private CancellationTokenSource cancelSpin;
        private Task operation;
        private Task<int?> statusPoll;
        private bool working, stopping;
        private int stopPhase;

        internal MainForm()
        {
            Text = "XYZ 轴点动 · FS02-00-010";
            Font = new Font("Microsoft YaHei UI", 10F);
            ForeColor = Ink;
            BackColor = Background;
            ClientSize = new Size(800, 655);
            MinimumSize = new Size(740, 645);
            StartPosition = FormStartPosition.CenterScreen;
            AutoScaleMode = AutoScaleMode.Dpi;

            var layout = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 10, Padding = new Padding(22, 14, 22, 16) };
            layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            foreach (int height in new[] { 76, 57, 65, 65, 65, 47, 47, 55, 27 })
                layout.RowStyles.Add(new RowStyle(SizeType.Absolute, height));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            Controls.Add(layout);

            var heading = new Panel { Dock = DockStyle.Fill, Margin = new Padding(4, 2, 4, 6) };
            var headingText = LabelFor("XYZ 轴点动", 24, Ink, FontStyle.Bold);
            headingText.Location = new Point(1, 3);
            headingText.Size = new Size(375, 42);
            heading.Controls.Add(headingText);
            var subtitle = LabelFor("FS02-00-010   /   USBCAN-II   /   500 kbps", 9.5F, Muted);
            subtitle.Location = new Point(3, 47);
            subtitle.Size = new Size(375, 20);
            heading.Controls.Add(subtitle);
            var step = LabelFor("编码器点动 1 mm / 次", 14, Accent, FontStyle.Bold);
            step.TextAlign = ContentAlignment.MiddleRight;
            step.Dock = DockStyle.Right;
            step.Width = 235;
            heading.Controls.Add(step);
            layout.Controls.Add(heading, 0, 0);

            var connection = new FlowLayoutPanel
            {
                Dock = DockStyle.Fill, BackColor = Surface, Padding = new Padding(13, 6, 8, 0),
                Margin = new Padding(0, 0, 0, 10), WrapContents = false
            };
            connection.Controls.Add(InlineLabel("设备索引", 75));
            device.Minimum = 0;
            device.Maximum = 15;
            device.Width = 53;
            device.Margin = new Padding(0, 4, 12, 0);
            connection.Controls.Add(device);
            connection.Controls.Add(InlineLabel("适配器通道", 96));
            channel.DropDownStyle = ComboBoxStyle.DropDownList;
            channel.Items.AddRange(new object[] { "通道 1", "通道 2" });
            channel.SelectedIndex = 0;
            channel.Width = 95;
            channel.Margin = new Padding(0, 4, 16, 0);
            connection.Controls.Add(channel);
            connect = ActionButton("连接总控", 102, Accent, Background);
            connect.Margin = new Padding(0, 0, 0, 0);
            connect.Click += ConnectClick;
            connection.Controls.Add(connect);
            layout.Controls.Add(connection, 0, 1);

            for (int i = 0; i < Axes.Length; i++)
                layout.Controls.Add(AxisRow(Axes[i]), 0, i + 2);

            stopSpin = ActionButton("停止试转", 94, Color.FromArgb(74, 62, 54), Ink);
            stopSpin.Click += (sender, args) =>
            {
                if (cancelSpin == null || cancelSpin.IsCancellationRequested)
                    return;
                cancelSpin.Cancel();
                SetStatus("正在减速停转…", false);
                UpdateControls();
            };
            layout.Controls.Add(MotorControlRow(true), 0, 5);
            layout.Controls.Add(MotorControlRow(false), 0, 6);

            var actions = new FlowLayoutPanel { Dock = DockStyle.Fill, Margin = new Padding(0, 6, 0, 5), WrapContents = false };
            refresh = ActionButton("读取 XYZ", 105, Surface, Ink);
            refresh.Click += (sender, args) => StartOperation("正在读取 XYZ 轴位置…", token =>
            {
                foreach (Axis axis in Axes)
                    ShowPosition(axis, controller.RefreshPosition(axis, token));
            }, "位置读取完成");
            actions.Controls.Add(refresh);

            stop = ActionButton("软件停止", 105, Color.FromArgb(114, 47, 53), Ink);
            stop.Click += StopClick;
            actions.Controls.Add(stop);
            recover = ActionButton("恢复", 88, Surface, Ink);
            recover.Click += (sender, args) => StartOperation("正在确认驱动器恢复…", token =>
            {
                int phase = controller.Recover(token);
                OnUi(() => stopPhase = phase);
            }, "恢复完成，可重新点动或试转");
            actions.Controls.Add(recover);

            diagnosticAxis.DropDownStyle = ComboBoxStyle.DropDownList;
            diagnosticAxis.Items.AddRange(new object[] { Axis.X, Axis.Y, Axis.Z });
            diagnosticAxis.SelectedIndex = 0;
            diagnosticAxis.Width = 56;
            diagnosticAxis.Margin = new Padding(13, 5, 4, 0);
            diagnosticAxis.AccessibleName = "选择要诊断的轴";
            actions.Controls.Add(diagnosticAxis);
            diagnose = ActionButton("诊断轴", 98, Surface, Ink);
            diagnose.Click += (sender, args) =>
            {
                var axis = (Axis)diagnosticAxis.SelectedItem;
                StartOperation("正在诊断 " + axis + " 轴…", token => controller.DiagnoseAxis(axis, token),
                    axis + " 轴编码器及标定原码已读取");
            };
            actions.Controls.Add(diagnose);
            layout.Controls.Add(actions, 0, 7);

            status = LabelFor("未连接", 10, Muted, FontStyle.Bold);
            status.Dock = DockStyle.Fill;
            status.AutoEllipsis = true;
            status.Margin = new Padding(1, 1, 1, 3);
            layout.Controls.Add(status, 0, 8);

            log = new RichTextBox
            {
                Dock = DockStyle.Fill, BackColor = Surface, ForeColor = Ink, ReadOnly = true,
                BorderStyle = BorderStyle.None, DetectUrls = false, WordWrap = true, TabStop = false,
                Margin = new Padding(0, 1, 0, 0), Font = new Font("Microsoft YaHei UI", 9F)
            };
            layout.Controls.Add(log, 0, 9);
            AppendLog("选择适配器通道，连接总控后可读取位置或点动。");
            UpdateControls();
            keepAlive.Tick += PollStatus;
            keepAlive.Start();
        }

        private Control AxisRow(Axis axis)
        {
            var row = new TableLayoutPanel
            {
                Dock = DockStyle.Fill, ColumnCount = 5, RowCount = 1,
                BackColor = Surface, Margin = new Padding(0, 0, 0, 7), Padding = new Padding(14, 6, 12, 6)
            };
            row.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 96));
            row.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            row.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 105));
            row.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 123));
            row.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 123));

            var axisLabel = LabelFor(axis + " 轴", 18, Ink, FontStyle.Bold);
            axisLabel.Dock = DockStyle.Fill;
            row.Controls.Add(axisLabel, 0, 0);

            var position = LabelFor("— mm", 15, Muted);
            position.Dock = DockStyle.Fill;
            positions.Add(axis, position);
            row.Controls.Add(position, 1, 0);

            var read = ActionButton("读位置", 96, Color.FromArgb(34, 51, 70), Ink);
            read.Dock = DockStyle.Fill;
            read.AccessibleName = "读取 " + axis + " 轴位置";
            read.Click += (sender, args) => StartOperation(axis + " 轴读取位置中…", token =>
            {
                OnUi(() => positions[axis].Text = "— mm");
                ShowPosition(axis, controller.RefreshPosition(axis, token));
            }, axis + " 轴位置已读取");
            readButtons.Add(read);
            row.Controls.Add(read, 2, 0);

            AddJogButton(row, axis, -1, 3);
            AddJogButton(row, axis, 1, 4);
            return row;
        }

        private void AddJogButton(TableLayoutPanel row, Axis axis, int direction, int column)
        {
            string delta = direction > 0 ? "+1" : "−1";
            var button = ActionButton(delta + " mm", 114, Color.FromArgb(42, 64, 86), Ink);
            button.Dock = DockStyle.Fill;
            button.AccessibleName = axis + " 轴 " + delta + " mm";
            button.Click += (sender, args) => StartOperation(axis + " 轴 " + delta + " mm 点动中…", token =>
            {
                OnUi(() => positions[axis].Text = "— mm");
                ShowPosition(axis, controller.Jog(axis, direction, token));
            }, axis + " 轴点动完成");
            jogButtons.Add(button);
            row.Controls.Add(button, column, 0);
        }

        private FlowLayoutPanel MotorControlRow(bool jog)
        {
            var panel = new FlowLayoutPanel
            {
                Dock = DockStyle.Fill, WrapContents = false, BackColor = Surface,
                Padding = new Padding(12, 4, 0, 0), Margin = new Padding(0, 0, 0, 3)
            };
            panel.Controls.Add(InlineLabel(jog ? "驱动点动" : "电机试转", 78));
            if (jog)
                AddMotorInput(panel, driveDistance, "点动距离（毫米）", "1.0", "mm", 82);
            AddMotorInput(panel, jog ? jogSpeed : motorSpeed, jog ? "点动电机转速（rpm）" : "试转电机转速（rpm）",
                "5", "rpm", 62);
            foreach (Axis axis in new[] { Axis.Y, Axis.Z })
            {
                AddMotorButton(panel, axis, 1, jog);
                AddMotorButton(panel, axis, -1, jog);
            }
            if (!jog)
                panel.Controls.Add(stopSpin);
            return panel;
        }

        private void AddMotorInput(FlowLayoutPanel panel, TextBox input, string name, string initial, string unit, int width)
        {
            input.AccessibleName = name;
            input.Text = initial;
            input.Width = width;
            input.Margin = new Padding(0, 5, 6, 0);
            input.TextAlign = HorizontalAlignment.Center;
            panel.Controls.Add(input);
            panel.Controls.Add(InlineLabel(unit, 35));
        }

        private void AddMotorButton(FlowLayoutPanel panel, Axis axis, int direction, bool jog)
        {
            string name = axis + (jog ? (direction > 0 ? " +" : " −") :
                                       (direction > 0 ? " 正转" : " 反转"));
            Color color = jog ? Color.FromArgb(42, 88, 87) : Color.FromArgb(40, 77, 76);
            var button = ActionButton(name, 86, color, Ink);
            button.AccessibleName = name + (jog ? "，按输入距离点动" : "，按输入转速持续试转");
            button.Click += (sender, args) =>
            {
                TextBox speedInput = jog ? jogSpeed : motorSpeed;
                int amount = 0;
                ushort rpm;
                if (jog && !TryReadMotorAmount(driveDistance.Text, out amount))
                {
                    SetStatus("请输入有效的正数距离，单位为毫米。", true);
                    driveDistance.Focus();
                    driveDistance.SelectAll();
                    return;
                }
                if (!ushort.TryParse(speedInput.Text.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out rpm) || rpm == 0)
                {
                    SetStatus("请输入有效的正整数转速，单位为 rpm。", true);
                    speedInput.Focus();
                    speedInput.SelectAll();
                    return;
                }
                if (jog)
                {
                    string action = string.Format(CultureInfo.InvariantCulture,
                        "{0} {1:0.###} mm，{2} rpm，正在驱动点动…", name, amount / 1000m, rpm);
                    StartOperation(action, token =>
                    {
                        OnUi(() => positions[axis].Text = "— mm");
                        controller.MoveMotor(axis, direction, amount, rpm, true, token);
                    }, axis + " 驱动点动完成");
                    return;
                }
                if (working || stopping)
                    return;
                cancelSpin = new CancellationTokenSource();
                CancellationToken stopToken = cancelSpin.Token;
                string caption = string.Format(CultureInfo.InvariantCulture,
                    "{0} {1} rpm，持续试转，可点「停止试转」。", name, rpm);
                StartOperation(caption, token =>
                {
                    OnUi(() => positions[axis].Text = "— mm");
                    controller.SpinMotor(axis, direction, rpm, stopToken, token);
                }, axis + " 电机已停稳");
            };
            jogButtons.Add(button);
            panel.Controls.Add(button);
        }

        private static bool TryReadMotorAmount(string text, out int milliUnits)
        {
            milliUnits = 0;
            decimal amount;
            if (!decimal.TryParse(text.Trim(), NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out amount) ||
                amount <= 0m || amount > int.MaxValue / 1000m)
                return false;
            decimal scaled = amount * 1000m;
            if (scaled != decimal.Truncate(scaled))
                return false;
            milliUnits = (int)scaled;
            return true;
        }

        private static Label LabelFor(string text, float size, Color color, FontStyle style = FontStyle.Regular)
        {
            return new Label { Text = text, TextAlign = ContentAlignment.MiddleLeft, ForeColor = color, Font = new Font("Microsoft YaHei UI", size, style) };
        }

        private static Label InlineLabel(string text, int width)
        {
            var label = LabelFor(text, 9.5F, Muted);
            label.Size = new Size(width, 32);
            label.Margin = new Padding(0);
            return label;
        }

        private static Button ActionButton(string caption, int width, Color background, Color foreground)
        {
            var button = new Button
            {
                Text = caption, Width = width, Height = 34, Margin = new Padding(0, 0, 9, 0),
                BackColor = background, ForeColor = foreground, FlatStyle = FlatStyle.Flat,
                UseVisualStyleBackColor = false, Cursor = Cursors.Hand
            };
            button.FlatAppearance.BorderSize = 0;
            return button;
        }

        private void ConnectClick(object sender, EventArgs args)
        {
            if (controller != null)
            {
                StartOperation("正在断开…", token =>
                {
                    controller.Dispose();
                    OnUi(() =>
                    {
                        controller = null;
                        stopPhase = 0;
                        ClearPositions();
                    });
                }, "已断开连接");
                return;
            }

            uint deviceIndex = (uint)device.Value;
            uint channelIndex = (uint)channel.SelectedIndex;
            StartOperation("正在连接 CAN 和总控…", token =>
            {
                var candidate = new Fs02Controller(new ControlCan(deviceIndex, channelIndex), PostLog);
                try
                {
                    int phase = candidate.Start(token);
                    OnUi(() =>
                    {
                        stopPhase = phase;
                        controller = candidate;
                    });
                }
                catch
                {
                    candidate.Dispose();
                    throw;
                }
            }, "总控已连接");
        }

        private void StartOperation(string caption, Action<CancellationToken> action, string success)
        {
            if (working || stopping)
                return;
            working = true;
            cancel = new CancellationTokenSource();
            UpdateControls();
            SetStatus(caption, false);
            operation = ExecuteAsync(action, success, cancel);
        }

        private async Task ExecuteAsync(Action<CancellationToken> action, string success, CancellationTokenSource source)
        {
            try
            {
                Exception failure = null;
                try
                {
                    if (statusPoll != null)
                        await statusPoll;
                    await Task.Run(() => action(source.Token));
                }
                catch (OperationCanceledException)
                {
                    AppendLog("已取消后续事务操作。");
                    return;
                }
                catch (Exception error)
                {
                    failure = error;
                }

                if (stopping)
                    return;
                if (failure == null)
                {
                    SetStatus(stopPhase == 0 ? success : StopDescription(), false);
                    return;
                }
                if (controller != null)
                {
                    int? phase = await Task.Run(() => TryReadStopPhase(source.Token));
                    if (!stopping)
                        stopPhase = phase ?? -1;
                }
                if (!stopping)
                {
                    SetStatus(failure.Message, true);
                    if (stopPhase > 0)
                        AppendLog(StopDescription());
                }
            }
            finally
            {
                source.Dispose();
                cancel = null;
                if (cancelSpin != null)
                {
                    cancelSpin.Dispose();
                    cancelSpin = null;
                }
                working = false;
                UpdateControls();
            }
        }

        private int? TryReadStopPhase(CancellationToken token)
        {
            try { return controller.StopPhase(token); }
            catch (Exception) { return null; }
        }

        private async void PollStatus(object sender, EventArgs args)
        {
            // Firmware latches a stop after host silence. Use a read-only SDO
            // while idle; active operations already send regular SDO traffic.
            if (controller == null || working || stopping || statusPoll != null)
                return;
            var poll = Task.Run(() => TryReadStopPhase(CancellationToken.None));
            statusPoll = poll;
            int phase = (await poll) ?? -1;
            statusPoll = null;
            if (working || stopping || controller == null || phase == stopPhase)
                return;

            stopPhase = phase;
            if (phase == 0)
                SetStatus("总控在线，可点动", false);
            else if (phase < 0)
                SetStatus("总控状态读取失败，请检查 CAN 连接。", true);
            else
                SetStatus(StopDescription(), false);
            UpdateControls();
        }

        private async void StopClick(object sender, EventArgs args)
        {
            if (stopping || controller == null)
                return;
            stopping = true;
            UpdateControls();
            SetStatus("正在请求总控停止…", false);
            if (working)
            {
                cancel.Cancel();
                await operation;
            }
            if (statusPoll != null)
                await statusPoll;

            ClearPositions();
            try
            {
                stopPhase = await Task.Run(() => controller.Stop(CancellationToken.None));
                SetStatus(StopDescription(), false);
            }
            catch (Exception error)
            {
                stopPhase = -1;
                SetStatus(error.Message, true);
            }
            finally
            {
                stopping = false;
                UpdateControls();
            }
        }

        private string StopDescription()
        {
            return stopPhase == 2 ? "总控已停稳，可按「恢复」重新允许点动。" : "总控停止阶段 " + stopPhase;
        }

        private void UpdateControls()
        {
            bool connected = controller != null;
            bool idle = !working && !stopping;
            connect.Text = connected ? "断开" : "连接总控";
            connect.Enabled = idle;
            device.Enabled = channel.Enabled = idle && !connected;
            driveDistance.Enabled = idle;
            jogSpeed.Enabled = idle;
            motorSpeed.Enabled = idle;
            refresh.Enabled = idle && connected && stopPhase == 0;
            diagnose.Enabled = diagnosticAxis.Enabled = refresh.Enabled;
            foreach (Button button in readButtons)
                button.Enabled = refresh.Enabled;
            foreach (Button button in jogButtons)
                button.Enabled = refresh.Enabled;
            stop.Enabled = connected && !stopping;
            stopSpin.Enabled = connected && !stopping && cancelSpin != null && !cancelSpin.IsCancellationRequested;
            recover.Enabled = idle && connected && stopPhase == 2;
        }

        private void ClearPositions()
        {
            foreach (Label label in positions.Values)
                label.Text = "— mm";
        }

        private void ShowPosition(Axis axis, int um)
        {
            OnUi(() =>
            {
                positions[axis].Text = (um / 1000.0).ToString("F3", CultureInfo.InvariantCulture) + " mm";
                AppendLog(axis + " 轴位置  " + positions[axis].Text);
            });
        }

        private void OnUi(Action action)
        {
            if (InvokeRequired)
                Invoke(action);
            else
                action();
        }

        private void PostLog(string message)
        {
            OnUi(() => AppendLog(message));
        }

        private void SetStatus(string message, bool error)
        {
            status.ForeColor = error ? ErrorColor : Accent;
            status.Text = message;
            AppendLog(message);
        }

        private void AppendLog(string message)
        {
            if (log.TextLength > 14000)
                log.Clear();
            log.AppendText(DateTime.Now.ToString("HH:mm:ss") + "   " + message + Environment.NewLine);
            log.ScrollToCaret();
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (working || stopping)
            {
                e.Cancel = true;
                AppendLog(cancelSpin != null ? "电机试转正在处理。可先点「停止试转」。" :
                                               "当前事务仍在处理。可先点「软件停止」。");
            }
            else if (statusPoll != null && !statusPoll.IsCompleted)
            {
                e.Cancel = true;
                keepAlive.Stop();
                CloseAfterPoll(statusPoll);
            }
            base.OnFormClosing(e);
        }

        private async void CloseAfterPoll(Task<int?> poll)
        {
            await poll;
            Close();
        }

        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            keepAlive.Dispose();
            if (controller != null)
            {
                controller.Dispose();
                controller = null;
            }
            base.OnFormClosed(e);
        }

        [STAThread]
        private static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
        }
    }
}
