//
// The Teseo-LIV4F of the GPS board for Renode, on I2C: text out, 0xFF when there is none, and the $PSTM commands of
// App/drivers/teseo. Written with the factory configuration in its flash; after the save and the restart, 5 solutions per second.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class AcwTeseo : II2CPeripheral
    {
        public AcwTeseo(IMachine machine)
        {
            thread = machine.ObtainManagedThread(Tick, 10u, "teseo");
            flash["231"] = "980056"; flash["232"] = "0"; flash["200"] = "63F64C"; flash["303"] = "1.00";
            Reset();
            thread.Start();
        }

        // the reset of the board does not touch the flash of the module
        public void Reset()
        {
            Start();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)     // only the address: app/qwiic.c looks for the module
            {
                return;
            }
            var s = Encoding.ASCII.GetString(data);
            var star = s.LastIndexOf('*');
            if(s.Length < 6 || s[0] != '$' || star < 0 || !s.EndsWith("\r\n") || s.Substring(star + 1, 2) != Sum(s.Substring(1, star - 1)))
            {
                BadCommands++;
                return;
            }
            var f = s.Substring(1, star - 1).Split(',');
            if(f[0] == "PSTMGETPAR")
            {
                Say("PSTMSETPAR," + f[1] + "," + (f[1][0] == '3' ? flash : ram)[f[1].Substring(1)]);
            }
            else if(f[0] == "PSTMSETPAR")
            {
                ram[f[1].Substring(1)] = f[2];
                Say("PSTMSETPAROK," + f[1]);
            }
            else if(f[0] == "PSTMSAVEPAR")
            {
                Saves++;
                flash = new Dictionary<string, string>(ram);
                Say("PSTMSAVEPAROK");
            }
            else if(f[0] == "PSTMSRR")
            {
                Start();
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = output.Count > 0 ? output.Dequeue() : (byte)0xFF;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        public int Saves { get; private set; }
        public int BadCommands { get; private set; }

        private void Start()
        {
            ram = new Dictionary<string, string>(flash);
            low = Hex(ram["231"]);
            high = Hex(ram["232"]);
            period = (int)Math.Round(double.Parse(ram["303"], CultureInfo.InvariantCulture) * 10);
            wait = 10;
            output.Clear();
        }

        private void Tick()
        {
            tenths++;
            if(--wait > 0)
            {
                return;
            }
            wait = period;
            var s = tenths / 10;
            var t = $"{12 + s / 3600 % 12:00}{s / 60 % 60:00}{s % 60:00}.{tenths % 10}00";
            if((low & 0x40) != 0) Say($"GNRMC,{t},A,4527.85266,N,00911.51898,E,1.9,90.0,261226,,,A");
            if((low & 0x2) != 0) Say($"GNGGA,{t},4527.85266,N,00911.51898,E,1,17,0.8,121.30,M,47.5,M,,");
            if((low & 0x4) != 0) Say("GNGSA,A,3,02,05,07,13,15,18,20,27,30,,,,1.6,0.8,1.4,1");
            if((high & 0x4000) != 0) Say($"PSTMPVRAW,{t},4527.85266,N,00911.51898,E,1,17,0.8,121.30,M,47.5,M,-0.612,0.123,0.634,1.6,0.9");
            if((low & 0x8000000) != 0) Say("PSTMKFCOV,2.5,3.0,3.3,16.0,0.3,0.1,0.1,0.1");
        }

        private void Say(string body)
        {
            foreach(var b in Encoding.ASCII.GetBytes("$" + body + "*" + Sum(body) + "\r\n"))
            {
                if(output.Count < 4096)
                {
                    output.Enqueue(b);
                }
            }
        }

        private static string Sum(string s)
        {
            var x = 0;
            foreach(var c in s)
            {
                x ^= c;
            }
            return x.ToString("X2");
        }

        private static uint Hex(string s)
        {
            return Convert.ToUInt32(s.Replace("0x", ""), 16);
        }

        private readonly Queue<byte> output = new Queue<byte>();
        private Dictionary<string, string> flash = new Dictionary<string, string>();
        private Dictionary<string, string> ram;
        private uint low, high;
        private int period, wait, tenths;
        private readonly IManagedThread thread;
    }
}
