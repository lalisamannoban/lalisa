using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;

namespace XYZJog
{
    internal sealed class CanFrame
    {
        internal readonly uint Id;
        internal readonly byte[] Data;

        internal CanFrame(uint id, byte[] data)
        {
            Id = id;
            Data = data;
        }
    }

    internal interface ICanTransport : IDisposable
    {
        void Send(CanFrame frame);
        IEnumerable<CanFrame> Receive();
    }

    internal sealed unsafe class ControlCan : ICanTransport
    {
        private const string Driver = "ControlCAN.dll";
        private const uint DeviceType = 4; // VCI_USBCAN2
        private readonly uint device;
        private readonly uint channel;
        private readonly NativeFrame[] buffer = new NativeFrame[256];
        private bool open;

        [StructLayout(LayoutKind.Sequential)]
        private struct NativeFrame
        {
            internal uint Id;
            internal uint Timestamp;
            internal byte TimeFlag, SendType, RemoteFlag, ExtendedFlag, Length;
            internal fixed byte Data[8];
            internal fixed byte Reserved[3];
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct InitConfig
        {
            internal uint AcceptanceCode, AcceptanceMask, Reserved;
            internal byte Filter, Timing0, Timing1, Mode;
        }

        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_OpenDevice(uint type, uint device, uint reserved);
        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_CloseDevice(uint type, uint device);
        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_InitCAN(uint type, uint device, uint channel, ref InitConfig config);
        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_StartCAN(uint type, uint device, uint channel);
        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_Transmit(uint type, uint device, uint channel, NativeFrame* frames, uint length);
        [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
        private static extern int VCI_Receive(uint type, uint device, uint channel, NativeFrame* frames, uint length, int wait);

        internal ControlCan(uint device, uint channel)
        {
            this.device = device;
            this.channel = channel;
            if (!File.Exists(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, Driver)))
                throw new IOException("请把 USB-CAN Tool 自带的 32 位 ControlCAN.dll 放在程序所在目录。");

            try
            {
                if (VCI_OpenDevice(DeviceType, device, 0) != 1)
                    throw new IOException("打开 USBCAN-II 失败。请检查设备索引和 USB 连接，并关闭占用适配器的 USB-CAN Tool。");
                open = true;
                var config = new InitConfig
                {
                    AcceptanceMask = uint.MaxValue,
                    Filter = 2, // 标准帧
                    Timing0 = 0x00,
                    Timing1 = 0x1C // 500 kbps
                };
                if (VCI_InitCAN(DeviceType, device, channel, ref config) != 1 ||
                    VCI_StartCAN(DeviceType, device, channel) != 1)
                    throw new IOException("CAN 通道初始化或启动失败。");
            }
            catch (DllNotFoundException error)
            {
                throw new IOException("加载 ControlCAN.dll 失败。请检查创芯驱动和 DLL 的依赖。", error);
            }
            catch (BadImageFormatException error)
            {
                throw new IOException("ControlCAN.dll 位数不匹配。此程序使用创芯的 32 位 DLL。", error);
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        public void Send(CanFrame frame)
        {
            var native = new NativeFrame { Id = frame.Id, Length = (byte)frame.Data.Length, SendType = 1 };
            for (int i = 0; i < frame.Data.Length; i++)
                native.Data[i] = frame.Data[i];
            if (VCI_Transmit(DeviceType, device, channel, &native, 1) != 1)
                throw new IOException("CAN 帧发送失败。请检查适配器连接和总线。");
        }

        public IEnumerable<CanFrame> Receive()
        {
            fixed (NativeFrame* frames = buffer)
            {
                int count = VCI_Receive(DeviceType, device, channel, frames, (uint)buffer.Length, 0);
                if (count < 0 || count > buffer.Length)
                    throw new IOException("CAN 接收失败，适配器可能已断开。");

                var received = new List<CanFrame>(count);
                for (int i = 0; i < count; i++)
                {
                    NativeFrame* frame = frames + i;
                    if (frame->RemoteFlag != 0 || frame->ExtendedFlag != 0 || frame->Length > 8)
                        continue;
                    var payload = new byte[frame->Length];
                    for (int n = 0; n < payload.Length; n++)
                        payload[n] = frame->Data[n];
                    received.Add(new CanFrame(frame->Id, payload));
                }
                return received;
            }
        }

        public void Dispose()
        {
            if (!open)
                return;
            open = false;
            VCI_CloseDevice(DeviceType, device);
        }
    }
}
