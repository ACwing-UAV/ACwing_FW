//
// The two devices of the ACwing Flow for Renode, on I2C: VL53L1X (register numbers of 16 bits) and the flow bridge. Only what
// the drivers of App/ use: 30 ranges and 100 frames per second. Unplugged: 0xFF is read, writes are lost (the model of the bus
// cannot refuse the address).
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class AcwQwiicFlow : II2CPeripheral
    {
        public AcwQwiicFlow(IMachine machine, bool tof)
        {
            this.tof = tof;
            Millimetres = 1200;
            thread = machine.ObtainManagedThread(Sample, tof ? 30u : 100u, "qwiic samples");
            Reset();
            thread.Start();
        }

        public void Reset()
        {
            Array.Clear(reg, 0, reg.Length);
            if(tof)
            {
                reg[0xE5] = 1; reg[0x10F] = 0xEA; reg[0x110] = 0xCC; reg[0x30] = 1; reg[0xDF] = 0x40;
            }
            else
            {
                reg[0] = 0xF1; reg[1] = 0x10; reg[2] = 0x01; reg[8] = 90;
            }
        }

        public void Write(byte[] data)
        {
            var n = tof ? 2 : 1;
            if(data.Length < n)
            {
                return;
            }
            address = tof ? (data[0] << 8) | data[1] : data[0];
            for(var i = n; i < data.Length && !Unplugged; i++, address++)
            {
                reg[address & 0x1FF] = data[i];
                if(tof && address == 0x86)
                {
                    reg[0x31] = 0;
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++, address++)
            {
                r[i] = Unplugged ? (byte)0xFF : reg[address & 0x1FF];
                if(!tof && address == 2)
                {
                    reg[2] = 0x01;
                }
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        public bool Unplugged { get; set; }
        public int Millimetres { get; set; }

        private void Sample()
        {
            if(!tof)
            {
                reg[2] = 0x03;
                reg[0x0B] = 100;
            }
            else if(reg[0x87] == 0x40)
            {
                reg[0x31] = 1;
                reg[0x89] = 9;
                reg[0x96] = (byte)(Millimetres >> 8);
                reg[0x97] = (byte)Millimetres;
            }
        }

        private int address;
        private readonly byte[] reg = new byte[0x200];
        private readonly bool tof;
        private readonly IManagedThread thread;
    }
}
