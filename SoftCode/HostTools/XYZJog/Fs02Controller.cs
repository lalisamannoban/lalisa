using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Threading;

namespace XYZJog
{
    internal enum Axis { Y = 1, Z = 2, X = 3 }

    internal sealed class Fs02Controller : IDisposable
    {
        private const uint Node = 1;
        private const uint HeartbeatId = 0x700 + Node;
        private const uint SdoRequest = 0x600 + Node;
        private const uint SdoReply = 0x580 + Node;
        private const byte Operational = 0x05;
        private const uint CommitMagic = 0xA55A0100;
        private const uint ReadPositionMode = 22;
        private const uint MotorJogMode = 189;
        private const uint MotorAngleMode = 190;
        private const uint MotorSpinMode = 191;
        private const ushort MotorSpinControl = 0x401F;
        private const byte MotorReportSubindex = 9;
        private const int StepUm = 1000;
        // Indexed by firmware axis number (Y = 1, Z = 2, X = 3).
        private static readonly uint[] EncoderReadModes = { 0, 153, 154, 164 };
        private static readonly uint[] HomeReadModes = { 0, 176, 181, 161 };
        private static readonly uint[] MaximumReadModes = { 0, 177, 182, 163 };
        private readonly ICanTransport can;
        private readonly Action<string> log;
        private byte nmtState;

        internal Fs02Controller(ICanTransport transport, Action<string> log)
        {
            can = transport;
            this.log = log;
        }

        internal int Start(CancellationToken token)
        {
            WaitForHeartbeat(false, token);
            if (nmtState != Operational)
            {
                token.ThrowIfCancellationRequested();
                can.Send(new CanFrame(0, new byte[] { 1, (byte)Node, 0, 0, 0, 0, 0, 0 }));
                WaitForHeartbeat(true, token);
            }
            WaitUntil(() => Read(0x401E, 0, token) == 1, 3000, "总控的上电位置查询尚未结束。", token);
            return StopPhase(token);
        }

        internal int StopPhase(CancellationToken token)
        {
            return (int)Read(0x401D, 0, token);
        }

        internal int RefreshPosition(Axis axis, CancellationToken token)
        {
            RunTransaction(axis, ReadPositionMode, null, token);
            return ReadPosition(axis, token);
        }

        internal void DiagnoseAxis(Axis axis, CancellationToken token)
        {
            int axisId = (int)axis;
            ReadRaw(axis, EncoderReadModes[axisId], "当前编码器", token);
            uint home = ReadRaw(axis, HomeReadModes[axisId], "零点", token);
            uint maximum = ReadRaw(axis, MaximumReadModes[axisId], "远端", token);
            if (axis == Axis.X && home >= maximum)
                throw new InvalidOperationException("X 轴零点原码必须小于远端原码，请核对标定。");
        }

        private uint ReadRaw(Axis axis, uint mode, string name, CancellationToken token)
        {
            RunTransaction(axis, mode, null, token);
            uint raw = Read((ushort)(0x3200 + (int)axis), 1, token);
            log(string.Format("{0} 轴{1}原码 0x{2:X8}（{2}）", axis, name, raw));
            return raw;
        }

        internal int Jog(Axis axis, int direction, CancellationToken token)
        {
            if (direction != -1 && direction != 1)
                throw new ArgumentOutOfRangeException("direction");

            int from = RefreshPosition(axis, token);
            int delta = direction * StepUm;
            int target = checked(from + delta);
            int limit = axis == Axis.X ? 2000000 : axis == Axis.Y ? 450000 : 230000;
            if (from < 0 || from > limit || target < 0 || target > limit)
                throw new InvalidOperationException(axis + " 轴的起点或目标超出协议行程。");
            log(string.Format(CultureInfo.InvariantCulture, "{0} 轴  {1:+0;-0} mm    {2:F3} → {3:F3} mm",
                axis, direction, from / 1000.0, target / 1000.0));

            // X uses an absolute target. Y/Z use a signed displacement and the fresh sample.
            RunTransaction(axis, axis == Axis.X ? 1u : 2u, axis == Axis.X ? target : delta, token);
            return ReadPosition(axis, token);
        }

        internal void MoveMotor(Axis axis, int direction, int amount, ushort rpm, bool jog, CancellationToken token)
        {
            if (axis != Axis.Y && axis != Axis.Z) throw new ArgumentOutOfRangeException("axis");
            if (direction != -1 && direction != 1) throw new ArgumentOutOfRangeException("direction");
            if (amount <= 0) throw new ArgumentOutOfRangeException("amount");
            if (rpm == 0) throw new ArgumentOutOfRangeException("rpm");
            uint mode = jog ? MotorJogMode : MotorAngleMode;
            ushort reportIndex = (ushort)(0x3200 + (int)axis);
            try
            {
                Read(reportIndex, MotorReportSubindex, token);
            }
            catch (InvalidOperationException e)
            {
                throw new InvalidOperationException("总控未提供可调转速和距离的结果，请更新总控与分控固件。", e);
            }
            uint txn = RunTransaction(axis, mode, direction * amount, token, rpm);
            uint report = Read(reportIndex, MotorReportSubindex, token);
            int completion = unchecked((sbyte)(report & 255)) * direction;
            if (Read(0x4020, 1, token) != txn || (report >> 8) != 0 ||
                completion <= 0)
                throw new InvalidOperationException("驱动器回报与本次事务或目标增量不符。");
            string percentage = completion == 127 ? "至少 127%" : completion == 1 ? "约 1%" :
                                completion.ToString(CultureInfo.InvariantCulture) + "%";
            log(string.Format(CultureInfo.InvariantCulture, "{0} 电机已停稳，实测位移为指令的 {1}", axis, percentage));
        }

        private static bool IsMotorMode(uint mode)
        {
            return mode == MotorJogMode || mode == MotorAngleMode || mode == MotorSpinMode;
        }

        internal void SpinMotor(Axis axis, int direction, ushort rpm, CancellationToken stopSpin, CancellationToken token)
        {
            if (axis != Axis.Y && axis != Axis.Z) throw new ArgumentOutOfRangeException("axis");
            if (direction != -1 && direction != 1) throw new ArgumentOutOfRangeException("direction");
            if (rpm == 0) throw new ArgumentOutOfRangeException("rpm");
            try
            {
                if (Read(MotorSpinControl, 0, token) != 1)
                    throw new InvalidOperationException("持续试转协议版本不匹配。");
            }
            catch (InvalidOperationException error)
            {
                throw new InvalidOperationException("当前总控固件不支持持续试转。", error);
            }
            if (!stopSpin.IsCancellationRequested)
                RunTransaction(axis, MotorSpinMode, direction, token, rpm, stopSpin);
        }

        internal int Stop(CancellationToken token)
        {
            Write(0x401C, 0, 1, token);
            WaitUntil(() => StopPhase(token) == 2, 3500, "停止请求已发送，但总控尚未确认停稳。", token);
            return 2;
        }

        internal int Recover(CancellationToken token)
        {
            if (StopPhase(token) != 2)
                throw new InvalidOperationException("总控尚未报告停稳。");
            Write(0x401C, 0, 2, token);
            WaitUntil(() =>
            {
                if (StopPhase(token) == 0) return true;
                uint status = Read(0x401D, 1, token);
                if ((status & 0xffff0000u) == 0x52430000u && (status & 0xff00u) != 0)
                    throw new InvalidOperationException(RecoveryFailure(status));
                return false;
            }, 5000, "总控尚未确认恢复。", token);
            return 0;
        }

        private static string RecoveryFailure(uint status)
        {
            uint axis = status & 0xffu;
            string name = axis == 1u ? "Y 轴驱动器" : axis == 2u ? "Z 轴驱动器" : "分控";
            switch ((status >> 8) & 0xffu)
            {
                case 1: return "恢复已中断，设备仍处于停止状态。";
                case 2: return name + "通信失败，设备仍处于停止状态。";
                case 3: return name + "未达到可恢复的状态，请查看驱动器报警。";
                case 4: return name + "当前位置超出已配置的行程范围，恢复未完成。";
                case 5:
                case 7: return name + "未能确认当前位置和停稳状态，恢复未完成。";
                case 255: return "总控未收到分控的恢复确认，请检查板间 CAN 和分控固件。";
                default: return name + "未完成恢复，设备仍处于停止状态。";
            }
        }

        private int ReadPosition(Axis axis, CancellationToken token)
        {
            ushort index = (ushort)(0x3100 + (int)axis);
            if (Read(index, 8, token) == 0)
                throw new InvalidOperationException(axis + " 轴没有有效的位置样本。");
            return unchecked((int)Read(index, 3, token));
        }

        private uint RunTransaction(Axis axis, uint mode, int? target, CancellationToken token, ushort rpm = 0,
                                    CancellationToken stopSpin = default(CancellationToken))
        {
            if (StopPhase(token) != 0)
                throw new InvalidOperationException("总控处于停止状态。");
            if (nmtState != Operational)
                throw new InvalidOperationException("总控未处于运行态，请重新连接。");
            if (Read(0x401A, 0, token) != 0)
                throw new InvalidOperationException("总控已有事务正在执行。");
            uint txn = unchecked(Read(0x4009, 0, token) + 1);
            if (txn == 0)
                txn = 1;

            ushort index = (ushort)(0x3000 + (int)axis);
            Write(0x4014, 0, 0, token);
            Write(0x4000, 0, txn, token);
            Write(0x4001, 0, 1u << (int)axis, token);
            Write(0x4002, 0, 0, token);
            Write(0x4003, 0, 0, token);
            Write(0x4004, 0, 0, token);
            Write(index, 1, mode, token);
            if (target.HasValue)
                Write(index, 3, unchecked((uint)target.Value), token);
            if (rpm != 0)
                Write(index, 5, rpm, token);
            try
            {
                Write(0x4005, 0, CommitMagic ^ txn, token);
                var renew = new Stopwatch();
                bool stopSent = false;
                WaitUntil(() =>
                {
                    if (TransactionDone(axis, mode, txn, token))
                        return true;
                    if (mode == MotorSpinMode && (!renew.IsRunning || renew.ElapsedMilliseconds >= 200 ||
                        (!stopSent && stopSpin.IsCancellationRequested)))
                    {
                        stopSent = stopSpin.IsCancellationRequested;
                        Write(MotorSpinControl, stopSent ? (byte)2 : (byte)1, txn, token);
                        renew.Restart();
                    }
                    return false;
                }, rpm != 0 ? Timeout.Infinite : 35000,
                    TransactionName(axis, mode) + "超时，未收到事务 " + txn + " 的完成状态。", token);
            }
            catch (TimeoutException error)
            {
                throw new TimeoutException(error.Message + " 请先核实轴状态，再进行下一次点动。", error);
            }
            return txn;
        }

        private bool TransactionDone(Axis axis, uint mode, uint txn, CancellationToken token)
        {
            if (Read(0x4020, 1, token) != txn)
                throw new InvalidOperationException("槽位事务号改变，请确认只有一个上位机在发送。");
            uint state = Read(0x4020, 2, token);
            if (state == 4 || state == 8)
                return false;
            if (state != 5)
            {
                uint diagnosis = Read(0x4020, 3, token);
                string detail = IsMotorMode(mode)
                    ? MotorTestFailure(Read((ushort)(0x3200 + (int)axis), MotorReportSubindex, token), mode)
                    : (diagnosis & 0x00FF00FF) == 0x00010008 ? ExecutionFailure(axis, mode) : "";
                throw new InvalidOperationException(string.Format("{0}失败（事务 {1}，状态 0x{2:X2}，诊断 0x{3:X8}）。{4}",
                    TransactionName(axis, mode), txn, state, diagnosis, detail));
            }
            if (Read(0x4020, 1, token) != txn)
                throw new InvalidOperationException("完成状态所属的事务已改变。");
            return true;
        }

        private static string TransactionName(Axis axis, uint mode)
        {
            int axisId = (int)axis;
            string prefix = axis + " 轴";
            if (mode == MotorSpinMode) return axis + " 电机持续试转";
            if (mode == MotorAngleMode) return axis + " 电机试转";
            if (mode == MotorJogMode) return axis + " 轴驱动点动";
            if (mode == ReadPositionMode) return prefix + "读取当前位置";
            if (mode == EncoderReadModes[axisId]) return prefix + "读取编码器原码";
            if (mode == HomeReadModes[axisId]) return prefix + "读取零点原码";
            if (mode == MaximumReadModes[axisId]) return prefix + "读取远端原码";
            return prefix + "点动";
        }

        private static string MotorTestFailure(uint report, uint mode)
        {
            uint reason = report >> 8;
            uint detail = report & 0xff;
            if (mode == MotorSpinMode && reason == 1 && detail == 20)
                return "试转控制信号中断，分控已请求停转。";
            if (reason == 3)
            {
                switch (detail)
                {
                    case 1: return "驱动器当前未进入位置模式。";
                    case 2: return "驱动器控制字不允许点动，请核对使能及 Halt 状态。";
                    case 3: return "等待 500 ms 后，位置或速度仍未稳定。";
                    case 4: return "驱动器处于 Quick Stop，需要重新初始化驱动器。";
                    case 5: return "驱动器报告了故障，请查看驱动器的报警记录。";
                    case 6: return "驱动器尚未使能。";
                    case 7: return "驱动器报告位置偏差。";
                    case 8: return "驱动器 CANopen 节点处于停止态。";
                    case 9: return "上次目标与当前位置偏差过大，或旧目标超出限位。";
                    case 10: return "准备点动时电机位置发生变化。";
                    case 15: return "设定转速超出驱动器允许值，或驱动器的加减速参数无效。";
                    case 21: return "驱动器未确认切换试转所需的运行模式。";
                }
            }
            if (reason == 4)
            {
                switch (detail)
                {
                    case 11: return "原点开关触发，已停止该方向。";
                    case 12: return "已到驱动器行程限位或制动余量不足。";
                    case 13: return "远端限位未确认，尚无可返回行程。先用 Y− / Z− 向原点点动，再在已走过的范围内正向返回。原点已触发时仅允许一次短距离退出。";
                    case 14: return "已到可返回行程边界，需保留制动余量。请减小正向距离，或先向原点方向点动。";
                }
            }
            if (mode == MotorJogMode && reason == 6)
                return "当前驱动器的位置分辨率、换算系数或速度不支持这个步长。";
            if (reason == 5)
            {
                switch (detail)
                {
                    case 16: return "上一次定位的确认位未清除。";
                    case 17: return "驱动器未确认接收本次定位目标。";
                    case 18: return "电机反馈显示运动方向与指令相反。";
                    case 19: return mode == MotorSpinMode ? "电机未在规定时间内停稳。" : "电机未在驱动器的到位窗口内停稳。";
                }
            }
            switch (reason)
            {
                case 1: return "驱动动作被停止。";
                case 2: return "驱动器 CANopen 读写失败，请检查对应驱动器供电、节点及 CAN 连接。";
                case 3: return "驱动器未就绪，请查看驱动报警、位置模式及使能状态。";
                case 4: return "原点开关或驱动器行程限制阻止了该方向的动作。";
                case 5: return "驱动未在时限内确认目标，或实际转量偏离目标。";
                case 6: return "驱动器返回的每圈计数或速度参数不支持本次试转。";
                case 7: return "尚未确认驱动停稳。";
                case 8: return "试转结束，驱动器原速度参数恢复失败。";
                case 9: return "分控收到重复或过期的请求，本次未启动。";
                case 255: return "未收到本次分控回报，请核对分控固件和板间 CAN。";
                default: return "";
            }
        }

        private static string ExecutionFailure(Axis axis, uint mode)
        {
            int axisId = (int)axis;
            if (mode == ReadPositionMode)
                return " 可用「诊断轴」区分编码器回包和标定异常。";
            if (mode == EncoderReadModes[axisId])
                return " 控制板未取得有效编码器回包，请检查读数头供电和 RS485 链路。";
            if (mode == HomeReadModes[axisId] || mode == MaximumReadModes[axisId])
                return " 控制板无法读取该标定原码。";
            return "";
        }

        private void WaitForHeartbeat(bool requireOperational, CancellationToken token)
        {
            WaitUntil(() =>
            {
                bool received = false;
                foreach (CanFrame frame in can.Receive())
                {
                    Observe(frame);
                    received |= frame.Id == HeartbeatId && frame.Data.Length > 0;
                }
                return received && (requireOperational ? nmtState == Operational : nmtState != 0);
            }, 3200, requireOperational ? "未收到总控的运行心跳 0x701 / 05。" : "未收到总控心跳 0x701，请检查 CAN 通道与接线。", token);
        }

        private void Observe(CanFrame frame)
        {
            if (frame.Id == HeartbeatId && frame.Data.Length > 0)
                nmtState = frame.Data[0];
            if (frame.Id == 0x80 + Node && frame.Data.Length == 8)
                log("总控 EMCY  " + BitConverter.ToString(frame.Data).Replace('-', ' '));
        }

        private uint Read(ushort index, byte sub, CancellationToken token)
        {
            return Exchange(index, sub, 0x40, 0, 0x43, token);
        }

        private void Write(ushort index, byte sub, uint value, CancellationToken token)
        {
            Exchange(index, sub, 0x23, value, 0x60, token);
        }

        private uint Exchange(ushort index, byte sub, byte request, uint value, byte expected, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            foreach (CanFrame frame in can.Receive())
                Observe(frame);
            token.ThrowIfCancellationRequested();

            byte low = (byte)index;
            byte high = (byte)(index >> 8);
            can.Send(new CanFrame(SdoRequest, new byte[] { request, low, high, sub,
                (byte)value, (byte)(value >> 8), (byte)(value >> 16), (byte)(value >> 24) }));
            byte[] reply = null;
            WaitUntil(() =>
            {
                foreach (CanFrame frame in can.Receive())
                {
                    Observe(frame);
                    byte[] data = frame.Data;
                    if (frame.Id == SdoReply && data.Length == 8 && data[1] == low && data[2] == high && data[3] == sub &&
                        (data[0] == expected || data[0] == 0x80) && reply == null)
                        reply = data;
                }
                return reply != null;
            }, 700, string.Format("对象 0x{0:X4}:{1:X2} 没有应答。", index, sub), token, 5);

            uint response = (uint)reply[4] | ((uint)reply[5] << 8) | ((uint)reply[6] << 16) | ((uint)reply[7] << 24);
            if (reply[0] == 0x80)
                throw new InvalidOperationException(string.Format("总控拒绝 0x{0:X4}:{1:X2}，SDO 中止码 0x{2:X8}。", index, sub, response));
            return response;
        }

        private static void WaitUntil(Func<bool> condition, int timeout, string message, CancellationToken token, int interval = 45)
        {
            var watch = Stopwatch.StartNew();
            while (timeout == Timeout.Infinite || watch.ElapsedMilliseconds < timeout)
            {
                token.ThrowIfCancellationRequested();
                if (condition())
                    return;
                token.WaitHandle.WaitOne(interval);
            }
            throw new TimeoutException(message);
        }

        public void Dispose()
        {
            can.Dispose();
        }
    }
}
