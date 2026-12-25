# Actuator Kinematics & Geometry Math

The repository enforces key mechanical constraints inside `src/actuators/config.py` before any CAD solid is built so invalid gearboxes fail fast.

---

## 1. Planetary Gearbox

With the outer ring gear fixed, sun gear as input, and planet carrier as output:

- **Reduction ratio:**
  $$R = 1 + \frac{Z_r}{Z_s}$$
  Default (`Z_s = 12, Z_p = 18, Z_r = 48`): $R = 1 + 48/12 = 5.0\text{:1}$.
- **Coaxial pitch constraint:**
  $$Z_r = Z_s + 2 Z_p$$
- **Equal-spacing assembly constraint:**
  $$(Z_s + Z_r) \bmod N_p = 0$$
- **Planet center radius:**
  $$r_{\text{carrier}} = \frac{m (Z_s + Z_p)}{2}$$

---

## 2. Cycloidal Drive

With $N$ lobes on the cycloid disc and $N_p = N + 1$ fixed outer ring pins arranged on pitch radius $R$ with eccentricity $e$ and effective pin radius $r_r$:

- **Reduction ratio:**
  $$R_{\text{gear}} = N$$
  Default (`N = 11`, `12` outer pins): **11:1** (output rotates opposite to input).
- **Shortened epitrochoid profile:**
  $$\psi(\theta) = \operatorname{atan2}\!\left(\sin(N\theta),\; \frac{R}{e(N+1)} - \cos(N\theta)\right)$$
  $$x(\theta) = R\cos\theta - e\cos((N+1)\theta) - r_r\cos(\theta - \psi)$$
  $$y(\theta) = R\sin\theta - e\sin((N+1)\theta) - r_r\sin(\theta - \psi)$$
- **Undercut avoidance (trochoid ratio):**
  $$K_1 = \frac{e(N+1)}{R} < 1 \quad (\text{target } 0.4 \le K_1 \le 0.75)$$
- **Output pin hole sizing:**
  $$D_{\text{hole}} = d_{\text{pin}} + 2e + c_{xy}$$

---

## 3. Harmonic (Strain-Wave) Drive

With a 2-lobe elliptical wave generator, fixed rigid circular spline ($Z_c$ teeth), and flexible output cup flexspline ($Z_f$ teeth):

- **Tooth difference constraint:** $Z_c - Z_f = 2$ (both even).
- **Reduction ratio:**
  $$R = \frac{Z_f}{Z_c - Z_f} = \frac{Z_f}{2}$$
  Default (`Z_f = 60, Z_c = 62`): **30:1**.
- **Wave generator ellipse:**
  Given undeformed flexspline inner radius $r_i$ and radial deflection $\delta \approx m$:
  $$a = r_i + \delta - \frac{c_{xy}}{2}, \qquad b = r_i - \delta - \frac{c_{xy}}{2}$$
  Because the perimeter of an ellipse with small eccentricity changes by only $\approx \frac{1}{4}(\delta / r_i)^2$ (< 0.05% for default geometry), the flexspline deforms almost purely in bending without hoop stretching.
