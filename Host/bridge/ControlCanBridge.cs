using System;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;

internal static unsafe class ControlCanBridge
{
    private const string Driver = "ControlCAN.dll";
    private static readonly object OutputLock = new object();
    private static volatile bool receiving;
    private static bool opened;
    private static Thread reader;
    private static uint deviceType, device, channel;

    [StructLayout(LayoutKind.Sequential)]
    internal struct NativeFrame
    {
        internal uint Id, Timestamp;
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

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr LoadLibrary(string path);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_OpenDevice(uint type, uint index, uint reserved);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_CloseDevice(uint type, uint index);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_InitCAN(uint type, uint index, uint bus, ref InitConfig config);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_StartCAN(uint type, uint index, uint bus);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_Transmit(uint type, uint index, uint bus, NativeFrame* frames, uint count);
    [DllImport(Driver, CallingConvention = CallingConvention.StdCall)]
    private static extern int VCI_Receive(uint type, uint index, uint bus, NativeFrame* frames, uint count, int wait);

    private static void Line(string value)
    {
        lock (OutputLock)
        {
            Console.WriteLine(value);
            Console.Out.Flush();
        }
    }

    private static string[] Split(string line)
    {
        return line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
    }

    internal static NativeFrame ParseFrame(string[] words)
    {
        if (words.Length != 4 || (words[1] != "S" && words[1] != "E") || words[3].Length != 16)
            throw new FormatException("expected TX S/E hex_id hex_16");
        var native = new NativeFrame { ExtendedFlag = (byte)(words[1] == "E" ? 1 : 0),
                                       Length = 8, SendType = 1 };
        native.Id = uint.Parse(words[2], NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);
        if (native.Id > (native.ExtendedFlag == 1 ? 0x1FFFFFFFu : 0x7FFu))
            throw new FormatException("CAN identifier out of range");
        for (int i = 0; i < 8; ++i)
            native.Data[i] = byte.Parse(words[3].Substring(i * 2, 2), NumberStyles.AllowHexSpecifier,
                                        CultureInfo.InvariantCulture);
        return native;
    }

    internal static string FormatFrame(NativeFrame* frame)
    {
        if (frame->RemoteFlag != 0 || frame->Length != 8 || frame->ExtendedFlag > 1 ||
            frame->Id > (frame->ExtendedFlag == 1 ? 0x1FFFFFFFu : 0x7FFu))
            return null;
        var payload = new byte[8];
        for (int i = 0; i < payload.Length; ++i)
            payload[i] = frame->Data[i];
        return String.Format(CultureInfo.InvariantCulture, "RX {0} {1:X} {2}",
                             frame->ExtendedFlag == 1 ? "E" : "S", frame->Id,
                             BitConverter.ToString(payload).Replace("-", ""));
    }

    private static InitConfig BuildConfig(uint bitrate)
    {
        var config = new InitConfig { AcceptanceMask = uint.MaxValue, Filter = 1, Timing1 = 0x1C };
        switch (bitrate)
        {
            case 10000: config.Timing0 = 0x31; break;
            case 20000: config.Timing0 = 0x18; break;
            case 50000: config.Timing0 = 0x09; break;
            case 100000: config.Timing0 = 0x04; break;
            case 125000: config.Timing0 = 0x03; break;
            case 250000: config.Timing0 = 0x01; break;
            case 500000: break;
            case 800000: config.Timing1 = 0x16; break;
            case 1000000: config.Timing1 = 0x14; break;
            default: throw new FormatException("unsupported CAN bitrate");
        }
        return config;
    }

    private static void Receive()
    {
        var buffer = new NativeFrame[64];
        try
        {
            fixed (NativeFrame* frames = buffer)
            {
                while (receiving)
                {
                    int count = VCI_Receive(deviceType, device, channel, frames, (uint)buffer.Length, 0);
                    if (count < 0 || count > buffer.Length)
                        throw new IOException("VCI_Receive failed");
                    for (int i = 0; i < count; ++i)
                    {
                        string reply = FormatFrame(frames + i);
                        if (reply != null)
                            Line(reply);
                    }
                    if (count == 0)
                        Thread.Sleep(4);
                }
            }
        }
        catch (Exception error)
        {
            receiving = false;
            Line("ERR RX " + error.Message);
        }
    }

    private static void Open(string[] words, string dll)
    {
        if (opened)
            throw new InvalidOperationException("adapter already opened");
        if (words.Length != 1 && words.Length != 5)
            throw new FormatException("expected OPEN [type index channel bitrate]");
        deviceType = words.Length == 1 ? 4u : uint.Parse(words[1], CultureInfo.InvariantCulture);
        device = words.Length == 1 ? 0u : uint.Parse(words[2], CultureInfo.InvariantCulture);
        channel = words.Length == 1 ? 0u : uint.Parse(words[3], CultureInfo.InvariantCulture);
        uint bitrate = words.Length == 1 ? 500000u : uint.Parse(words[4], CultureInfo.InvariantCulture);
        var config = BuildConfig(bitrate);
        if (channel > 1 || deviceType == 0)
            throw new FormatException("invalid device type or channel");
        if (LoadLibrary(dll) == IntPtr.Zero)
            throw new IOException("ControlCAN.dll load failed (" + Marshal.GetLastWin32Error() + ")");
        if (VCI_OpenDevice(deviceType, device, 0) != 1)
            throw new IOException("VCI_OpenDevice failed");
        opened = true;
        try
        {
            if (VCI_InitCAN(deviceType, device, channel, ref config) != 1 ||
                VCI_StartCAN(deviceType, device, channel) != 1)
                throw new IOException("VCI_InitCAN or VCI_StartCAN failed");
            receiving = true;
            reader = new Thread(Receive) { IsBackground = true };
            reader.Start();
        }
        catch
        {
            Close();
            throw;
        }
    }

    private static void Close()
    {
        receiving = false;
        if (reader != null)
        {
            reader.Join();
            reader = null;
        }
        if (opened)
        {
            opened = false;
            VCI_CloseDevice(deviceType, device);
        }
    }

    private static int SelfTest()
    {
        if (IntPtr.Size != 4 || Marshal.SizeOf(typeof(NativeFrame)) != 24 ||
            Marshal.SizeOf(typeof(InitConfig)) != 16)
            throw new InvalidOperationException("unexpected x86 ABI");
        var config = BuildConfig(500000);
        if (config.Filter != 1 || config.Timing0 != 0 || config.Timing1 != 0x1C)
            throw new InvalidOperationException("unexpected CAN filter or bitrate");
        string[] fixtures = { "S 701 1122334402000000", "E 10001011 FA00000000000000" };
        foreach (string fixture in fixtures)
        {
            var frame = ParseFrame(Split("TX " + fixture));
            if (FormatFrame(&frame) != "RX " + fixture)
                throw new InvalidOperationException("frame round trip failed");
        }
        foreach (string invalid in new[] { "TX X 701 0000000000000000", "TX S 800 0000000000000000",
                                           "TX E 20000000 0000000000000000", "TX S 701 00" })
        {
            try { ParseFrame(Split(invalid)); }
            catch (FormatException) { continue; }
            throw new InvalidOperationException("malformed frame accepted");
        }
        Line("OK SELF-TEST x86");
        return 0;
    }

    private static int Main(string[] args)
    {
        if (args.Length == 1 && args[0] == "--self-test")
        {
            try { return SelfTest(); }
            catch (Exception error) { Line("ERR SELF-TEST " + error.Message); return 1; }
        }
        string dll = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, Driver);
        if (args.Length == 2 && args[0] == "--dll")
            dll = Path.GetFullPath(args[1]);
        else if (args.Length != 0)
        {
            Line("ERR ARGS expected --dll path or --self-test");
            return 2;
        }
        try
        {
            string line;
            while ((line = Console.ReadLine()) != null)
            {
                string[] words = Split(line);
                if (words.Length == 0)
                    continue;
                string verb = words[0];
                try
                {
                    switch (verb)
                    {
                        case "OPEN":
                            Open(words, dll);
                            Line("OK OPEN");
                            break;
                        case "TX":
                            if (!opened || !receiving)
                                throw new InvalidOperationException("adapter is not open");
                            NativeFrame frame = ParseFrame(words);
                            if (VCI_Transmit(deviceType, device, channel, &frame, 1) != 1)
                                throw new IOException("VCI_Transmit failed");
                            break;
                        case "CLOSE":
                            if (words.Length != 1) throw new FormatException("expected CLOSE");
                            Close();
                            Line("OK CLOSE");
                            break;
                        case "QUIT":
                            if (words.Length != 1) throw new FormatException("expected QUIT");
                            return 0;
                        default:
                            throw new FormatException("unknown bridge command");
                    }
                }
                catch (Exception error)
                {
                    Line("ERR " + verb + " " + error.Message.Replace('\n', ' ').Replace('\r', ' '));
                }
            }
            return 0;
        }
        finally { Close(); }
    }
}
