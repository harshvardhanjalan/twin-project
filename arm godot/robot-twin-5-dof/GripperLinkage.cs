using Godot;

// Drives the gripper (J5) four-bar linkage. Attach to the RobotTwin root node.
// J5 = gear angle in degrees: 0 = closed, positive = open.
[Tool]
public partial class GripperLinkage : Node3D
{
	// Pin positions in metres, in the plane frame of node "J5_frame" (x = along wrist shaft, y = toward the jaw tips)
	static readonly Vector2 O1 = new Vector2(-0.03440f, 0.03310f), O2 = new Vector2(-0.06140f, 0.03310f);   // gear axes
	static readonly Vector2 B1 = new Vector2(-0.03430f, 0.06380f), B2 = new Vector2(-0.06550f, 0.06350f);   // gear lobe pin = jaw pin
	static readonly Vector2 C1 = new Vector2(-0.04290f, 0.08410f), C2 = new Vector2(-0.05690f, 0.08370f);   // jaw pin = link pin
	static readonly Vector2 D1 = new Vector2(-0.04250f, 0.05310f), D2 = new Vector2(-0.05250f, 0.05310f);   // link pin on the gripper body

	float _j5Degrees = 0f;
	Node3D _g1, _g2, _lA, _lB, _jw1, _jw2;

	[Export(PropertyHint.Range, "0,120,0.1")]
	public float J5Degrees
	{
		get => _j5Degrees;
		set { _j5Degrees = value; Apply(); }
	}

	public override void _Ready() { Apply(); }

	bool Find()
	{
		if (_g1 != null) return true;
		_g1  = FindChild("J5_gear1", true, false) as Node3D;
		_g2  = FindChild("J5_gear2", true, false) as Node3D;
		_lA  = FindChild("J5_linkA", true, false) as Node3D;
		_lB  = FindChild("J5_linkB", true, false) as Node3D;
		_jw1 = FindChild("J5_jaw1", true, false) as Node3D;
		_jw2 = FindChild("J5_jaw2", true, false) as Node3D;
		return _g1 != null && _g2 != null && _lA != null && _lB != null && _jw1 != null && _jw2 != null;
	}

	static Vector2 Rot(Vector2 v, float a)
	{
		float c = Mathf.Cos(a), s = Mathf.Sin(a);
		return new Vector2(c * v.X - s * v.Y, s * v.X + c * v.Y);
	}

	static bool Solve(Vector2 o, Vector2 b, Vector2 c, Vector2 d, float gearAngle, out Vector2 bn, out Vector2 cn)
	{
		bn = o + Rot(b - o, gearAngle);
		cn = c;
		float r1 = (c - b).Length(), r2 = (c - d).Length();
		Vector2 delta = d - bn;
		float dist = delta.Length();
		if (dist < 1e-9f || dist > r1 + r2 || dist < Mathf.Abs(r1 - r2)) return false;
		float a = (r1 * r1 - r2 * r2 + dist * dist) / (2f * dist);
		float h = Mathf.Sqrt(Mathf.Max(r1 * r1 - a * a, 0f));
		Vector2 m = bn + delta * (a / dist);
		Vector2 p = new Vector2(-delta.Y, delta.X) / dist;
		Vector2 s1 = m + p * h, s2 = m - p * h;
		cn = (s1 - c).LengthSquared() < (s2 - c).LengthSquared() ? s1 : s2;
		return true;
	}

	static float Ang(Vector2 v) { return Mathf.Atan2(v.Y, v.X); }

	void Apply()
	{
		if (!Find()) return;
		float th = Mathf.DegToRad(_j5Degrees);
		// gear 1 turns one way, gear 2 the other way (they mesh 1:1)
		if (!Solve(O1, B1, C1, D1, -th, out Vector2 b1n, out Vector2 c1n)) return;
		if (!Solve(O2, B2, C2, D2, th, out Vector2 b2n, out Vector2 c2n)) return;

		_g1.Rotation = new Vector3(0, 0, -th);
		_g2.Rotation = new Vector3(0, 0, th);
		_lB.Rotation = new Vector3(0, 0, Ang(c1n - D1) - Ang(C1 - D1));
		_lA.Rotation = new Vector3(0, 0, Ang(c2n - D2) - Ang(C2 - D2));

		float a1 = Ang(c1n - b1n) - Ang(C1 - B1);
		Vector2 t1 = b1n - Rot(B1, a1);
		_jw1.Position = new Vector3(t1.X, t1.Y, 0);
		_jw1.Rotation = new Vector3(0, 0, a1);

		float a2 = Ang(c2n - b2n) - Ang(C2 - B2);
		Vector2 t2 = b2n - Rot(B2, a2);
		_jw2.Position = new Vector3(t2.X, t2.Y, 0);
		_jw2.Rotation = new Vector3(0, 0, a2);
	}
}
