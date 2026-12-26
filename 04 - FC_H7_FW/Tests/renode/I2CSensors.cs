//
// Barometer LPS22DF and compass IIS2MDC for Renode, on I2C: the registers that the drivers of App/ use, 50 Hz when they are
// configured. Unplugged: 0xFF is read, writes are lost (the model of the bus cannot refuse the address).
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class AcwI2CSensor : II2CPeripheral
    {
        public AcwI2CSensor(IMachine machine, bool compass)
        {
            this.compass = compass;
            thread = machine.ObtainManagedThread(Sample, 50, "i2c sensor samples");
            Reset();
            thread.Start();
        }

        public void Reset()
        {
            Array.Clear(reg, 0, reg.Length);
            if(compass)
            {
                reg[0x4F] = 0x40;
                Put(0x68, 147, 2);          // 22.05, 0, 42 uT in the axes of the sensor
                Put(0x6C, 280, 2);
            }
            else
            {
                reg[0x0F] = 0xB4;
                Put(0x28, 98000 * 4096 / 100, 3);
                Put(0x2B, 2350, 2);
            }
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)            // only the address is called
            {
                return;
            }
            address = data[0];
            for(var i = 1; i < data.Length && !Unplugged; i++)
            {
                if(address == (compass ? 0x60 : 0x11) && (data[i] & (compass ? 0x20 : 0x04)) != 0)
                {
                    Reset();
                }
                else
                {
                    reg[address] = data[i];
                }
                address++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = Unplugged ? (byte)0xFF : reg[address];
                if(address == Status && !Unplugged)
                {
                    reg[address] = 0;
                }
                address++;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        public bool Unplugged { get; set; }

        private void Put(int at, int v, int bytes)
        {
            for(var i = 0; i < bytes; i++)
            {
                reg[at + i] = (byte)(v >> (8 * i));
            }
        }

        private void Sample()
        {
            if(compass ? reg[0x60] == 0x88 : reg[0x10] == 0x2A)
            {
                reg[Status] = (byte)(compass ? 0x08 : 0x03);
            }
        }

        private int Status { get { return compass ? 0x67 : 0x27; } }

        private byte address;
        private readonly byte[] reg = new byte[256];
        private readonly bool compass;
        private readonly IManagedThread thread;
    }
}
