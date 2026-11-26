using Godot;
using System;
using System.Net.Sockets;
using System.Threading;

// Receives joint angles from CODESYS over TCP and applies them to the robot joints.
// Add this as a child Node of RobotTwin (the node that has GripperLinkage.cs).
//
// First-test message: "CRD" + count (1 byte) + count x 4-byte REAL, angles in degrees,
// order J1..J5. This format is only used to prove the link and will be replaced later.
public partial class RobotLink : Node
{
    [Export] public string ServerIp = "127.0.0.1";
    [Export] public int ServerPort = 50003;
    [Export] public bool PrintValues = true;

    const string Header = "CRD";
    const int MaxValues = 16;

    readonly object _lock = new object();
    readonly float[] _latest = new float[MaxValues];
    readonly float[] _v = new float[MaxValues];
    int _latestCount = 0;
    string _status = "";
    string _lastPrintedStatus = "";
    volatile bool _running;
    Thread _thread;
    TcpClient _client;

    Node3D _j1, _j2, _j3, _j4;
    GripperLinkage _gripper;
    double _printTimer = 0;

    public override void _Ready()
    {
        Node robot = GetParent();
        _j1 = robot.FindChild("J1_pivot", true, false) as Node3D;
        _j2 = robot.FindChild("J2_pivot", true, false) as Node3D;
        _j3 = robot.FindChild("J3_pivot", true, false) as Node3D;
        _j4 = robot.FindChild("J4_pivot", true, false) as Node3D;
        _gripper = robot as GripperLinkage;

        if (_j1 == null || _j2 == null || _j3 == null || _j4 == null || _gripper == null)
            GD.PrintErr("RobotLink: joint nodes or GripperLinkage not found. " +
                        "Check that this node is a child of RobotTwin and the model is Assem_J5.glb.");

        _running = true;
        _thread = new Thread(Run) { IsBackground = true };
        _thread.Start();
    }

    void SetStatus(string s)
    {
        lock (_lock) { _status = s; }
    }

    // Background thread: connect, read, re-connect if the link drops.
    void Run()
    {
        byte[] buf = new byte[4096];
        while (_running)
        {
            try
            {
                SetStatus("connecting to " + ServerIp + ":" + ServerPort);
                _client = new TcpClient();
                _client.Connect(ServerIp, ServerPort);
                SetStatus("connected");
                NetworkStream stream = _client.GetStream();
                int have = 0;
                while (_running)
                {
                    if (have >= buf.Length) have = 0;   // safety: buffer full of garbage
                    int n = stream.Read(buf, have, buf.Length - have);
                    if (n <= 0) break;
                    have += n;
                    have = ParseFrames(buf, have);
                }
                SetStatus("connection closed");
            }
            catch (Exception e)
            {
                SetStatus("not connected: " + e.Message);
            }
            try { _client?.Close(); } catch { }
            if (_running) Thread.Sleep(1000);
        }
    }

    // Finds complete messages in the byte stream, keeps the newest values.
    // Returns how many unused bytes are left at the start of the buffer.
    int ParseFrames(byte[] buf, int have)
    {
        int hl = Header.Length;
        while (have >= hl + 1)
        {
            bool ok = true;
            for (int i = 0; i < hl; i++)
            {
                if (buf[i] != (byte)Header[i]) { ok = false; break; }
            }
            int count = ok ? buf[hl] : 0;
            if (!ok || count < 1 || count > MaxValues)
            {
                // not a valid message start: drop one byte and look again
                Buffer.BlockCopy(buf, 1, buf, 0, have - 1);
                have--;
                continue;
            }
            int need = hl + 1 + count * 4;
            if (have < need) break;   // wait for the rest of the message

            lock (_lock)
            {
                for (int k = 0; k < count; k++)
                    _latest[k] = BitConverter.ToSingle(buf, hl + 1 + k * 4);
                _latestCount = count;
            }
            Buffer.BlockCopy(buf, need, buf, 0, have - need);
            have -= need;
        }
        return have;
    }

    public override void _Process(double delta)
    {
        string st;
        int n;
        lock (_lock)
        {
            st = _status;
            n = _latestCount;
            Array.Copy(_latest, _v, MaxValues);
        }

        if (st != _lastPrintedStatus)
        {
            GD.Print("RobotLink: " + st);
            _lastPrintedStatus = st;
        }

        if (n < 5) return;
        for (int i = 0; i < 5; i++)
            if (float.IsNaN(_v[i]) || float.IsInfinity(_v[i])) return;
        if (_j1 == null || _j2 == null || _j3 == null || _j4 == null || _gripper == null) return;

        // J1 turns about the vertical axis; J2..J4 bend about their local X axis.
        _j1.Rotation = new Vector3(0, Mathf.DegToRad(_v[0]), 0);
        _j2.Rotation = new Vector3(Mathf.DegToRad(_v[1]), 0, 0);
        _j3.Rotation = new Vector3(Mathf.DegToRad(_v[2]), 0, 0);
        _j4.Rotation = new Vector3(Mathf.DegToRad(_v[3]), 0, 0);
        _gripper.J5Degrees = _v[4];

        _printTimer += delta;
        if (PrintValues && _printTimer >= 1.0)
        {
            _printTimer = 0;
            GD.Print("J1..J5 = " + _v[0].ToString("F1") + " | " + _v[1].ToString("F1") + " | " +
                     _v[2].ToString("F1") + " | " + _v[3].ToString("F1") + " | " + _v[4].ToString("F1"));
        }
    }

    public override void _ExitTree()
    {
        _running = false;
        try { _client?.Close(); } catch { }
    }
}
