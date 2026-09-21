# Closed-form inverse kinematics for the RV-8CRL

Implemented in `source/rv8crl_analytic_ik/src/rv8crl_ik.cpp`; this note is the derivation
the code follows line by line.

## 1. Structure the solver relies on

All joint frames in the URDF (`source/rv8crl_description/urdf/rv8crl_macro.xacro`) have
`rpy = 0`, so at `q = 0` every frame is parallel to the base. Writing `T(x,y,z)`
for a translation and `Rz`, `Ry` for rotations, the chain from `rv8crl_base` to
the tool is

```
base_T_tcp(q) = T(0,0,d0) Rz(q1) · T(0,0,d1) Ry(q2) · T(0,0,a2) Ry(q3)
              · T(ex,0,ez) Rz(q4) · T(0,0,d4) Ry(q5) · T(0,0,d6) Rz(q6) · flange_T_tcp
```

with, for the RV-8CRL, `d0 = 0`, `d1 = 0.39`, `a2 = 0.45`, `ex = −0.10`, `ez = 0`,
`d4 = 0.47`, `d6 = 0.085` (metres) and `flange_T_tcp = T(0, −0.0004, 0.1208)`.

`Geometry::fromUrdf` reads these numbers from the URDF and **refuses** any chain
that does not have this shape (non-zero `rpy`, a different axis sequence, or a
lateral offset that would break an intersection). Two consequences make the
problem decouple (Pieper's condition):

* J2's origin lies on J1's axis, so J1 and J2 intersect (the *shoulder*).
* J5's origin lies on J4's axis and J6's axis passes through J5's origin, so J4,
  J5 and J6 meet in one point, the *wrist centre* `c`.

Rotations about `y` in the `(x, z)` plane are written
`Ry(θ)·(x, z) = (x cosθ + z sinθ, −x sinθ + z cosθ)`.

## 2. Wrist centre

For a target `base_T_tcp`, the flange pose is `F = base_T_tcp · flange_T_tcp⁻¹`.
The last translation `T(0,0,d6)` happens before `Rz(q6)`, which does not move the
z-axis, so

```
c = p_F − d6 · z_F
```

and `c` depends on `q1, q2, q3` only (`Rz(q4)` does not move a point on its own axis).

## 3. Position: q1, q3, q2

Let `p = c − (0, 0, d0)`. Because every translation after `Rz(q1)` lies in the
x–z plane of that frame, `p = Rz(q1)·(r, 0, h + d1)` where `r` is a signed
horizontal reach:

```
ρ = √(px² + py²),   h = pz − d1
r = +ρ:  q1 = atan2(py, px)          r = −ρ:  q1 = atan2(py, px) + π
```

(If `ρ ≈ 0` the wrist centre is on the J1 axis — the shoulder singularity — and
`q1` is free; the solver uses the caller's hint, normally the seed.)

In the J2 frame the wrist centre is `(r, h) = Ry(q2)·u` with

```
u(q3) = (0, a2) + Ry(q3)·w,      w = (ex, ez + d4)
```

`Ry(q2)` is a rotation, so `|u|² = r² + h² = ρ² + h²`. Expanding,

```
|u|² = a2² + |w|² + 2 a2 (−ex sin q3 + wz cos q3)
```

and with `L = |w|`, `ψ = atan2(ex, wz)` the bracket is `L cos(q3 + ψ)`:

```
cos(q3 + ψ) = K / L,   K = (ρ² + h² − a2² − |w|²) / (2 a2)
q3 = −ψ ± acos(K / L)                      (elbow up / down; none if |K| > L)
```

For the RV-8CRL `ψ = atan2(−0.10, 0.47) = −0.2094`, and the limit
`q3 ∈ [0°, 165°]` usually leaves one elbow branch.

Given `q3` (hence `u`) and `r`, solve the 2×2 rotation for `q2`:

```
r =  ux cos q2 + uz sin q2
h = −ux sin q2 + uz cos q2
⇒ cos q2 = (ux r + uz h)/|u|²,  sin q2 = (uz r − ux h)/|u|²,  q2 = atan2(sin, cos)
```

## 4. Orientation: q4, q5, q6

Translations do not affect orientation, so

```
R_F = Rz(q1) Ry(q2 + q3) · Rz(q4) Ry(q5) Rz(q6)
R   = (Rz(q1) Ry(q2 + q3))ᵀ R_F = Rz(q4) Ry(q5) Rz(q6)      (ZYZ Euler angles)
```

With `Rz(a)Ry(b)Rz(c)` having third column `(cos a sin b, sin a sin b, cos b)` and
third row `(−sin b cos c, sin b sin c, cos b)`:

```
q5 = atan2(±√(R13² + R23²), R33)
q5 > 0:  q4 = atan2( R23,  R13),  q6 = atan2( R32, −R31)
q5 < 0:  q4 = atan2(−R23, −R13),  q6 = atan2(−R32,  R31)
```

If `√(R13² + R23²) ≈ 0` (the wrist singularity, `q5 = 0`) only `q4 + q6 =
atan2(R21, R11)` is determined; the solver keeps the caller's `q4` hint and sets
`q6` from the sum. `q5 = π` is outside the ±120° limit.

## 5. Branches and joint limits

2 (shoulder) × 2 (elbow) × 2 (wrist flip) = at most 8 solutions in `(−π, π]`.
Each joint value is then expanded by ±2π wherever the result stays inside the
limit. J4 (±200°) and J6 (±360°) span more than a full turn, so one geometric
branch can appear as up to four joint-space solutions. Everything outside the
limits is discarded; duplicates (e.g. `K = ±L`) are removed.

## 6. How it is checked

`source/rv8crl_analytic_ik/test/test_ik.cpp`:

* the Geometry read from the real URDF equals the numbers above;
* `ik(fk(q))` recovers `q` for 100,000 random in-limit configurations, and every
  returned solution satisfies `fk(q̂) = T` (residuals reported in the test log);
* poses near `q5 = 0` return finite solutions with the same residual bound;
* unreachable poses return an empty set;
* on 500 poses, a damped-least-squares solver started from 200 random seeds
  never finds an in-limit solution that the analytic set does not contain.

The independent ground truth in `bench_ik` is MoveIt's own `RobotState` forward
kinematics, not the solver's `fk()`.
