// Package kin implements the Reachy Mini head kinematics: closed-form IK and
// numerical FK for the 6-DOF Stewart platform. Ported from
// reference/reachy_mini_rust_kinematics/src/lib.rs; joint angles are radians,
// poses are row-major 4x4 transforms in the body frame.
package kin

import (
	_ "embed"
	"encoding/json"
	"errors"
	"math"
)

//go:embed kinematics_data.json
var dataJSON []byte

// ErrUnreachable reports an IK target outside the platform's workspace.
var ErrUnreachable = errors.New("kin: pose unreachable")

// Mat4 is a row-major homogeneous transform.
type Mat4 [16]float64

func Identity() Mat4 {
	return Mat4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}
}

func (a Mat4) Mul(b Mat4) Mat4 {
	var c Mat4
	for i := 0; i < 4; i++ {
		for j := 0; j < 4; j++ {
			var s float64
			for k := 0; k < 4; k++ {
				s += a[i*4+k] * b[k*4+j]
			}
			c[i*4+j] = s
		}
	}
	return c
}

// Inv inverts a rigid transform.
func (a Mat4) Inv() Mat4 {
	var inv Mat4
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			inv[i*4+j] = a[j*4+i]
		}
	}
	for i := 0; i < 3; i++ {
		inv[i*4+3] = -(a[i]*a[3] + a[4+i]*a[7] + a[8+i]*a[11])
	}
	inv[15] = 1
	return inv
}

func rotZ(a float64) Mat4 {
	c, s := math.Cos(a), math.Sin(a)
	m := Identity()
	m[0], m[1], m[4], m[5] = c, -s, s, c
	return m
}

// PoseXYZRPY builds a transform R = Rz(yaw)Ry(pitch)Rx(roll), t = (x,y,z),
// the inverse of EulerXYZ.
func PoseXYZRPY(x, y, z, roll, pitch, yaw float64) Mat4 {
	m := rotZ(yaw).Mul(rotAxis(0, 1, 0, pitch)).Mul(rotAxis(1, 0, 0, roll))
	m[3], m[7], m[11] = x, y, z
	return m
}

// Rodrigues rotation about a unit axis by angle a.
func rotAxis(ax, ay, az, a float64) Mat4 {
	c, s := math.Cos(a), math.Sin(a)
	t := 1 - c
	m := Identity()
	m[0] = c + ax*ax*t
	m[1] = ax*ay*t - az*s
	m[2] = ax*az*t + ay*s
	m[4] = ay*ax*t + az*s
	m[5] = c + ay*ay*t
	m[6] = ay*az*t - ax*s
	m[8] = az*ax*t - ay*s
	m[9] = az*ay*t + ax*s
	m[10] = c + az*az*t
	return m
}

type branch struct {
	platform  [3]float64
	tMotor    Mat4
	tMotorInv Mat4
	solution  float64
	jac       [3][6]float64 // platform velocity -> anchor point velocity
}

// Kin holds the platform geometry plus the FK seed, which tracks the last
// solved pose the way the official engine's does.
type Kin struct {
	rs, rp, zoff float64
	branches     [6]branch
	seed         Mat4
}

type motorData struct {
	Name           string      `json:"name"`
	Solution       float64     `json:"solution"`
	BranchPosition [3]float64  `json:"branch_position"`
	TMotorWorld    [][]float64 `json:"T_motor_world"`
}

type fileData struct {
	MotorArmLength float64     `json:"motor_arm_length"`
	RodLength      float64     `json:"rod_length"`
	HeadZOffset    float64     `json:"head_z_offset"`
	Motors         []motorData `json:"motors"`
}

func New() (*Kin, error) {
	var d fileData
	if err := json.Unmarshal(dataJSON, &d); err != nil {
		return nil, err
	}
	if len(d.Motors) != 6 {
		return nil, errors.New("kin: expected 6 motors in kinematics data")
	}
	k := &Kin{rs: d.MotorArmLength, rp: d.RodLength, zoff: d.HeadZOffset, seed: Identity()}
	k.seed[11] = d.HeadZOffset // FK seed starts at the neutral platform pose
	for i, m := range d.Motors {
		var tm Mat4
		for r := 0; r < 4; r++ {
			for c := 0; c < 4; c++ {
				tm[r*4+c] = m.TMotorWorld[r][c]
			}
		}
		sol := 1.0
		if m.Solution == 0 {
			sol = -1
		}
		b := branch{platform: m.BranchPosition, tMotor: tm, tMotorInv: tm.Inv(), solution: sol}
		px, py, pz := -m.BranchPosition[0], -m.BranchPosition[1], -m.BranchPosition[2]
		for j := 0; j < 3; j++ {
			b.jac[j][j] = 1
		}
		b.jac[0][4], b.jac[0][5] = -pz, py
		b.jac[1][3], b.jac[1][5] = pz, -px
		b.jac[2][3], b.jac[2][4] = -py, px
		k.branches[i] = b
	}
	return k, nil
}

// HeadZOffset is the height the IK/FK frames carry above the reported pose.
func (k *Kin) HeadZOffset() float64 { return k.zoff }

// ResetSeed re-seeds the numerical FK, e.g. after the head is moved by hand.
func (k *Kin) ResetSeed(pose Mat4) { k.seed = pose }

func wrapAngle(a float64) float64 {
	return a - 2*math.Pi*math.Floor((a+math.Pi)/(2*math.Pi))
}

// IK solves the 6 stewart joint angles for a platform pose. The pose is in the
// frame WITHOUT the head z offset; it is added here, as the Python engine does.
// bodyYaw rotates the platform target about z before solving.
func (k *Kin) IK(pose Mat4, bodyYaw float64) ([6]float64, error) {
	var q [6]float64
	p := pose
	p[2*4+3] += k.zoff
	if bodyYaw != 0 {
		p = rotZ(-bodyYaw).Mul(p)
	}
	for i, b := range k.branches {
		// Platform anchor expressed in the motor frame. The Python engine stores
		// inv(T_motor_world) and Rust IK re-inverts it, so IK uses T_motor_world.
		anchor := Mat4{1, 0, 0, b.platform[0], 0, 1, 0, b.platform[1], 0, 0, 1, b.platform[2], 0, 0, 0, 1}
		m := b.tMotor.Mul(p).Mul(anchor)
		px, py, pz := m[3], m[7], m[11]
		rs, rp := k.rs, k.rp
		x := px*px + 2*px*rs + py*py + pz*pz - rp*rp + rs*rs
		d := -math.Pow(px, 4) - 2*px*px*py*py - 2*px*px*pz*pz + 2*px*px*rp*rp + 2*px*px*rs*rs -
			math.Pow(py, 4) - 2*py*py*pz*pz + 2*py*py*rp*rp + 2*py*py*rs*rs -
			math.Pow(pz, 4) + 2*pz*pz*rp*rp - 2*pz*pz*rs*rs -
			math.Pow(rp, 4) + 2*rp*rp*rs*rs - math.Pow(rs, 4)
		if d < 0 {
			return q, ErrUnreachable
		}
		y := 2*py*rs + b.solution*math.Sqrt(d)
		q[i] = wrapAngle(2 * math.Atan2(y, x))
	}
	return q, nil
}

// IKSafe clamps body yaw to the mechanical limits, then solves IK.
// Returns [bodyYaw, j1..j6], mirroring inverse_kinematics_safe.
func (k *Kin) IKSafe(pose Mat4, bodyYaw, maxRelYaw, maxBodyYaw float64) ([7]float64, error) {
	var out [7]float64
	curYaw := math.Atan2(pose[1], pose[0])
	rel := clampF(-bodyYaw-curYaw, -maxRelYaw, maxRelYaw)
	target := clampF(curYaw+rel, -maxBodyYaw, maxBodyYaw)
	target = -target
	q, err := k.IK(pose, target)
	if err != nil {
		return out, err
	}
	out[0] = target
	copy(out[1:], q[:])
	return out, nil
}

func clampF(v, lo, hi float64) float64 {
	return math.Max(lo, math.Min(hi, v))
}

// legError computes rod-length errors and the distance Jacobian for a pose.
func (k *Kin) legError(pose Mat4, q [6]float64) ([6]float64, [6][6]float64) {
	var errors [6]float64
	var J [6][6]float64
	inv := pose.Inv()
	for i, b := range k.branches {
		// Arm tip (rs*cos, rs*sin, 0) in the motor frame, mapped to platform frame.
		// FK uses inv(T_motor_world), matching the stored transform in Rust.
		M := inv.Mul(b.tMotorInv)
		px, py := k.rs*math.Cos(q[i]), k.rs*math.Sin(q[i])
		ax := M[0]*px + M[1]*py + M[3]
		ay := M[4]*px + M[5]*py + M[7]
		az := M[8]*px + M[9]*py + M[11]
		dx, dy, dz := b.platform[0]-ax, b.platform[1]-ay, b.platform[2]-az
		errors[i] = k.rp - math.Sqrt(dx*dx+dy*dy+dz*dz)
		for c := 0; c < 6; c++ {
			J[i][c] = dx*b.jac[0][c] + dy*b.jac[1][c] + dz*b.jac[2][c]
		}
	}
	return errors, J
}

// FK advances the tracked seed one Newton/line-search step toward the pose the
// joint angles imply, then applies the body yaw. One call = one step, like the
// Rust engine; call repeatedly to converge.
func (k *Kin) FK(q [6]float64, bodyYaw float64) Mat4 {
	errs, J := k.legError(k.seed, q)
	if norm(errs[:]) > 1e-6 {
		V, ok := solve(J, errs)
		if ok {
			for i := 0; i < 16; i++ {
				T := Identity()
				T[3], T[7], T[11] = V[0], V[1], V[2]
				if n := math.Sqrt(V[3]*V[3] + V[4]*V[4] + V[5]*V[5]); n > 1e-6 {
					R := rotAxis(V[3]/n, V[4]/n, V[5]/n, n)
					for r := 0; r < 3; r++ {
						for c := 0; c < 3; c++ {
							T[r*4+c] = R[r*4+c]
						}
					}
				}
				cand := k.seed.Mul(T)
				newErrs, _ := k.legError(cand, q)
				if norm(newErrs[:]) < norm(errs[:]) {
					k.seed = cand
					break
				}
				for j := range V {
					V[j] *= 0.5
				}
			}
		}
	}
	out := k.seed
	if bodyYaw != 0 {
		out[11] -= k.zoff
		out = rotZ(bodyYaw).Mul(out)
		out[11] += k.zoff
	}
	return out
}

// PresentPose estimates the head pose from measured joints [bodyYaw, j1..j6],
// iterating FK and rejecting flipped solutions the way the Python engine does.
func (k *Kin) PresentPose(joints [7]float64) Mat4 {
	bodyYaw := joints[0]
	var q [6]float64
	copy(q[:], joints[1:])
	var t Mat4
	for attempt := 0; attempt < 10; attempt++ {
		for i := 0; i < 3; i++ {
			t = k.FK(q, bodyYaw)
		}
		roll, pitch, _ := EulerXYZ(t)
		if math.Abs(roll) <= math.Pi/2 && math.Abs(pitch) <= math.Pi/2 {
			break
		}
		bodyYaw += 0.001
		for i := range q {
			q[i] += 0.001
		}
		k.ResetSeed(Identity())
		k.seed[11] += k.zoff
	}
	t[11] -= k.zoff
	return t
}

// EulerXYZ returns (roll, pitch, yaw) for R = Rz(yaw) Ry(pitch) Rx(roll),
// matching scipy as_euler("xyz").
func EulerXYZ(m Mat4) (roll, pitch, yaw float64) {
	pitch = math.Asin(clampF(-m[8], -1, 1))
	if math.Abs(math.Cos(pitch)) < 1e-9 {
		return 0, pitch, math.Atan2(-m[1], m[5])
	}
	roll = math.Atan2(m[9], m[10])
	yaw = math.Atan2(m[4], m[0])
	return roll, pitch, yaw
}

func norm(v []float64) float64 {
	var s float64
	for _, x := range v {
		s += x * x
	}
	return math.Sqrt(s)
}

// solve inverts a 6x6 (Gauss-Jordan) and applies it to b.
func solve(A [6][6]float64, b [6]float64) ([6]float64, bool) {
	var M [6][7]float64
	for i := 0; i < 6; i++ {
		copy(M[i][:6], A[i][:])
		M[i][6] = b[i]
	}
	for col := 0; col < 6; col++ {
		piv := col
		for r := col + 1; r < 6; r++ {
			if math.Abs(M[r][col]) > math.Abs(M[piv][col]) {
				piv = r
			}
		}
		if math.Abs(M[piv][col]) < 1e-12 {
			return [6]float64{}, false
		}
		M[col], M[piv] = M[piv], M[col]
		for r := 0; r < 6; r++ {
			if r == col {
				continue
			}
			f := M[r][col] / M[col][col]
			for c := col; c < 7; c++ {
				M[r][c] -= f * M[col][c]
			}
		}
	}
	var x [6]float64
	for i := 0; i < 6; i++ {
		x[i] = M[i][6] / M[i][i]
	}
	return x, true
}
