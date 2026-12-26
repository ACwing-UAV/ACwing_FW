//
// The PC at the other end of the USB cable, for Renode: what an operating system and a program do with a serial port (CDC).
// It drives the model of the USB block (DesignWare_USB_OTG). What it reads goes into two files: the answers to the control
// requests as text, the bytes of the serial port as they are. usb_check.py reads them.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;
using Direction = Antmicro.Renode.Core.USB.Direction;

namespace Antmicro.Renode.Peripherals.USB
{
    public class AcwUsbPc : IDoubleWordPeripheral, IKnownSize
    {
        public AcwUsbPc(IMachine machine, IUSBDevice device)
        {
            this.machine = machine;
            this.device = device;
        }

        public void Files(string control, string data)
        {
            log = new StreamWriter(control) { AutoFlush = true };
            bytes = new FileStream(data, FileMode.Create);
        }

        // cable in: the bus is reset
        public void Plug()
        {
            link = device.ConnectUSB();
        }

        // descriptors, address, configuration, as an operating system does. Some ms after the reset
        public void Enumerate()
        {
            ep0 = link.ConnectEndpointSetup(0);
            Get("device", 0x0100, 0, 18, () =>
            ep0.SetAddress(5, () =>
            Get("config", 0x0200, 0, 9, () =>
            Get("config", 0x0200, 0, 255, () =>
            Get("string1", 0x0301, 0x0409, 255, () =>
            Get("string2", 0x0302, 0x0409, 255, () =>
            Get("string3", 0x0303, 0x0409, 255, () =>
            Configure(1))))))));
        }

        public void Configure(int value)
        {
            Write(new SetupPacket { Recipient = PacketRecipient.Device, Type = PacketType.Standard, Direction = Direction.HostToDevice,
                                    Request = 9, Value = (ushort)value }, () =>
            {
                Note("configured", value.ToString());
                if(value != 0 && output == null)
                {
                    output = link.ConnectEndpointWrite(1);
                    input = link.ConnectEndpointRead(1);
                    input.ReadPacket(Received);
                }
            });
        }

        // The line coding, many times in a row while the data flow. It is not written: the model takes the packet size of endpoint 0
        // (code 0 = 64 bytes) as 0 and throws away every packet of data that the PC sends there
        public void ReadLine(int times)
        {
            Read(Class(0x21, Direction.DeviceToHost, 0, 7), d =>
            {
                Note("line", Hex(d));
                if(times > 1)
                {
                    ReadLine(times - 1);
                }
            });
        }

        public void Dtr(bool on)
        {
            Write(Class(0x22, Direction.HostToDevice, (ushort)(on ? 1 : 0), 0), () => Note("dtr", on.ToString()));
        }

        // one packet, at most 64 bytes
        public void Send(string hex)
        {
            output.Write(Bytes(hex));
        }

        public void Reset() { }
        public uint ReadDoubleWord(long offset) { return 0; }
        public void WriteDoubleWord(long offset, uint value) { }
        public long Size => 4;

        private void Get(string name, ushort value, ushort index, ushort count, Action then)
        {
            var p = new SetupPacket { Recipient = PacketRecipient.Device, Type = PacketType.Standard, Direction = Direction.DeviceToHost,
                                      Request = 6, Value = value, Index = index, Count = count };
            Read(p, d =>
            {
                Note(name, Hex(d));
                then();
            });
        }

        // A read ends with a packet shorter than 64 bytes too: SetupRead() of Renode would wait for the full length
        private void Read(SetupPacket p, Action<byte[]> done)
        {
            var all = new List<byte>();
            Action<byte[]> packet = null;
            packet = d =>
            {
                all.AddRange(d);
                if(d.Length == 64 && all.Count < p.Count)
                {
                    ep0.ReadPacket(packet);
                    return;
                }
                Later(() =>
                {
                    ep0.Write(new byte[0]);
                    Later(() => done(all.ToArray()));
                });
            };
            ep0.SetupPacketWrite(p);
            ep0.ReadPacket(packet);
        }

        // without data
        private void Write(SetupPacket p, Action done)
        {
            ep0.SetupPacketWrite(p);
            Later(() => ep0.ReadPacket(_ => Later(done)));
        }

        // A real device that is not ready refuses the packet and the PC tries again; the model takes it at once and loses it
        private void Later(Action a) { machine.ScheduleAction(TimeInterval.FromMicroseconds(200), _ => a()); }

        private static SetupPacket Class(byte request, Direction way, ushort value, ushort count)
        {
            return new SetupPacket { Recipient = PacketRecipient.Interface, Type = PacketType.Class, Direction = way,
                                     Request = request, Value = value, Index = 0, Count = count };
        }

        private void Received(byte[] d)
        {
            bytes.Write(d, 0, d.Length);
            bytes.Flush();
            input.ReadPacket(Received);
        }

        private void Note(string name, string value) { log.WriteLine(name + " " + value); }
        private static string Hex(byte[] d) { return string.Concat(d.Select(x => x.ToString("x2"))); }

        private static byte[] Bytes(string hex)
        {
            return Enumerable.Range(0, hex.Length / 2).Select(i => Convert.ToByte(hex.Substring(2 * i, 2), 16)).ToArray();
        }

        private readonly IMachine machine;
        private readonly IUSBDevice device;
        private IUSBConnection link;
        private IUSBPipeSetup ep0;
        private IUSBPipeWrite output;
        private IUSBPipeRead input;
        private StreamWriter log;
        private FileStream bytes;
    }
}
