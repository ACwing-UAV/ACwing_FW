//
// LSM6DSV16X for Renode, on SPI: the registers that the driver of App/ uses, the FIFO in stream mode, INT1 at the
// watermark. A board at rest: gyroscope at 0, gravity in AccX, AccY, AccZ (g). Fault: 0 none, 1 unplugged (0xFF),
// 2 another sensor, 3 supply lost for a moment (registers and FIFO cleared, then 0 again).
// MgPerLsb: 0.976 for the LSM6DSV32X, the second IMU. One LSB of noise: a sensor that always says the same counts as stopped.
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class LSM6DSV16X : ISPIPeripheral
    {
        public LSM6DSV16X(IMachine machine)
        {
            Interrupt1 = new GPIO();
            thread = machine.ObtainManagedThread(Sample, 945, "imu samples");     // 960 Hz nominal, 1.6 % slow
            AccZ = 1.0;
            MgPerLsb = 0.488;
            Reset();
            thread.Start();
        }

        public void Reset()
        {
            Array.Clear(reg, 0, reg.Length);
            reg[0x0F] = 0x70;
            reg[0x12] = 0x44;
            fifo.Clear();
            wordByte = 0;
            first = true;
            Interrupt1.Set(false);
        }

        public byte Transmit(byte data)
        {
            if(first)
            {
                first = false;
                read = (data & 0x80) != 0;
                address = data & 0x7F;
                return 0;
            }
            if(Fault == 1)
            {
                return 0xFF;
            }
            if(read)
            {
                return ReadByte();
            }
            WriteByte(data);
            return 0;
        }

        public void FinishTransmission()
        {
            first = true;
        }

        public GPIO Interrupt1 { get; }
        public double AccX { get; set; }
        public double AccY { get; set; }
        public double AccZ { get; set; }
        public double MgPerLsb { get; set; }
        public double GyroZ { get; set; }                                         // LSB of 0.14 deg/s

        public int Fault
        {
            get { return fault; }
            set
            {
                fault = value;
                if(value == 3)
                {
                    Reset();
                    fault = 0;
                }
                Update();
            }
        }

        private byte ReadByte()
        {
            if(address >= 0x78)
            {
                if(fifo.Count == 0)
                {
                    return 0;
                }
                var b = fifo.Peek()[wordByte++];
                if(wordByte == 7)
                {
                    wordByte = 0;
                    fifo.Dequeue();
                    Update();
                }
                return b;
            }
            var a = address++;
            switch(a)
            {
            case 0x0F: return Fault == 2 ? (byte)0x6C : reg[a];
            case 0x1B: return (byte)fifo.Count;
            case 0x1C: return (byte)(fifo.Count >> 8);
            default:   return reg[a];
            }
        }

        private void WriteByte(byte data)
        {
            if(address == 0x01 && (data & 0x04) != 0)                             // SW_POR
            {
                Reset();
                first = false;
                return;
            }
            reg[address++ & 0x7F] = data;
            Update();
        }

        private void Put(int tag, double x, double y, double z)
        {
            var w = new byte[7];
            w[0] = (byte)(tag << 3);
            var v = new double[] { x, y, z };
            for(var i = 0; i < 3; i++)
            {
                var r = (short)Math.Round(v[i]);
                w[1 + 2 * i] = (byte)r;
                w[2 + 2 * i] = (byte)(r >> 8);
            }
            if(fifo.Count == 511)
            {
                fifo.Dequeue();
            }
            fifo.Enqueue(w);
        }

        private void Sample()
        {
            if(Fault == 1 || (reg[0x0A] & 7) != 6)
            {
                return;
            }
            noise = noise == 1 ? -1 : noise + 1;
            if((reg[0x11] & 0x0F) != 0 && (reg[0x09] >> 4) != 0)
            {
                Put(1, 0, 0, GyroZ + noise);
            }
            if((reg[0x10] & 0x0F) != 0 && (reg[0x09] & 0x0F) != 0)
            {
                Put(2, 1000 * AccX / MgPerLsb, 1000 * AccY / MgPerLsb, 1000 * AccZ / MgPerLsb + noise);
            }
            Update();
        }

        private void Update()
        {
            Interrupt1.Set(Fault != 1 && (reg[0x0D] & 8) != 0 && fifo.Count > 0 && fifo.Count >= reg[0x07]);
        }

        private bool first, read;
        private int address, wordByte, fault, noise;
        private readonly byte[] reg = new byte[128];
        private readonly Queue<byte[]> fifo = new Queue<byte[]>();
        private readonly IManagedThread thread;
    }
}
