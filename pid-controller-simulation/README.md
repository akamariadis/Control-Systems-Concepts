# 1D Cart PID Feedback Controller Simulation

A Python simulation of a discrete PID controller driving a 1D cart with viscous friction, using RK4 integration and anti-windup.

## Running

Run these commands from the `pid-controller-simulation/` folder:

```bash
pip install numpy matplotlib

python -m simulations.step_response     # single step response
python -m simulations.compare_tunings   # compare PID tunings
python -m unittest                      # run the tests
```

Each simulation also saves its plot as a PNG in the current folder.

---

## Mathematical Formulation

### Plant Dynamics (1D Cart)

The physical system models a 1D cart of mass $m$ experiencing linear viscous damping $b$, driven by an external horizontal actuator force $F(t)$. By Newton's Second Law of Motion, the governing second order differential equation is:

$$
m\ddot{x}(t) + b\dot{x}(t) = F(t)
$$

Where:
- $x(t)$ is the cart position ($\text{m}$)
- $\dot{x}(t) = v(t)$ is the cart velocity ($\text{m/s}$)
- $\ddot{x}(t) = a(t)$ is the cart acceleration ($\text{m/s}^2$)
- $m$ is the payload mass ($\text{kg}$)
- $b$ is the viscous damping coefficient ($\text{N}\cdot\text{s/m}$)
- $F(t) = u_{\text{sat}}(t)$ is the saturated control force applied to the cart ($\text{N}$)

**State-Space Representation**

To solve the dynamics numerically using standard ODE solvers, the second order differential equation is reduced to a system of two coupled first-order differential equations. Defining the state vector as $\mathbf{x}(t) = [x(t), \dot{x}(t)]^T$, the continuous-time state-space derivative is:

$$
\dot{\mathbf{x}}(t) = \mathbf{f}(\mathbf{x}(t), u_{\text{sat}}(t)) = \begin{bmatrix} \dot{x}(t) \\ \ddot{x}(t) \end{bmatrix} = \begin{bmatrix} \dot{x}(t) \\ \frac{1}{m}\left(u_{\text{sat}}(t) - b\dot{x}(t)\right) \end{bmatrix}
$$

In linear matrix form ($\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}u$):

$$
\begin{bmatrix} \dot{x} \\ \ddot{x} \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ 0 & -\frac{b}{m} \end{bmatrix} \begin{bmatrix} x \\ \dot{x} \end{bmatrix} + \begin{bmatrix} 0 \\ \frac{1}{m} \end{bmatrix} u_{\text{sat}}(t)
$$

**Laplace Transfer Function**

Taking the Laplace transform assuming zero initial conditions yields the open loop plant transfer function $G(s)$ from input force $F(s)$ to output position $X(s)$:

$$
G(s) = \frac{X(s)}{F(s)} = \frac{1}{ms^2 + bs} = \frac{1}{s(ms + b)}
$$

---

### Continuous PID Controller

The controller seeks to drive the tracking error $e(t)$ between the target reference setpoint $r(t)$ and the measured cart position $x(t)$ to zero:

$$
e(t) = r(t) - x(t)
$$

The ideal parallel continuous time PID control law computes the unconstrained control effort $u(t)$ as the sum of Proportional ($u_p$), Integral ($u_i$), and Derivative ($u_d$) terms:

$$
u(t) = K_p e(t) + K_i \int_{0}^{t} e(\tau)\,d\tau + K_d \frac{de(t)}{dt}
$$

Where:
- $K_p$ is the Proportional gain ($\text{N/m}$), providing restoring force proportional to current error.
- $K_i$ is the Integral gain ($\text{N}/(\text{m}\cdot\text{s})$), eliminating steady state offset by accumulating past error.
- $K_d$ is the Derivative gain ($\text{N}\cdot\text{s/m}$), injecting artificial damping based on the rate of error change.

**Derivative-on-Measurement (Derivative Kick Mitigation)**

Step changes in the setpoint $r(t)$ cause instantaneous discontinuities in $e(t)$, resulting in an impulse spike in the derivative term known as *derivative kick*. Since $\frac{dr(t)}{dt} = 0$ for a constant step setpoint, the derivative action can be computed directly on the negative velocity of the plant:

$$
u_d(t) = -K_d \frac{dx(t)}{dt}
$$

---

### Discrete-Time Controller Realization

For digital simulation over a fixed sampling period $\Delta t = t_k - t_{k-1}$ at discrete step index $k \in \{0, 1, 2, \dots, N\}$, the controller is initialized with $u_{i,-1} = 0$ and $x_{-1} = x_0$ (ensuring $u_{d,0} = 0$). The continuous operators are approximated via finite difference equations:

**Tracking Error:**

$$
e_k = r_k - x_k
$$

**Proportional Term:**

$$
u_{p,k} = K_p e_k
$$

**Integral Term (Backward Euler Approximation):**

$$
u_{i,k} = u_{i,k-1} + K_i e_k \Delta t
$$

**Derivative Term (Derivative-on-Measurement, Backward Finite Difference):**

$$
u_{d,k} = -K_d \left( \frac{x_k - x_{k-1}}{\Delta t} \right)
$$

*(In simulations with direct velocity feedback, $u_{d,k} = -K_d \dot{x}_k$ may be used instead.)*

**Total Unconstrained Control Output:**

$$
u_k = u_{p,k} + u_{i,k} + u_{d,k}
$$

*(When conditional anti windup is enabled in Section 4, the integral and total output above serve as tentative pre clamping values $\tilde{u}_{i,k}$ and $\tilde{u}_k$.)*

---

### Actuator Saturation & Anti-Windup

Physical motors and actuators are bounded by maximum hardware force limits $\pm U_{\max}$ (where $U_{\min} = -U_{\max}$). The raw controller command $u_k$ passes through a non-linear saturation block before reaching the plant:

$$
u_{\text{sat},k} = \text{sat}(u_k) = \max\left(U_{\min}, \, \min\left(U_{\max}, \, u_k\right)\right)
$$

Which expands piecewise to:

$$
u_{\text{sat},k} = \begin{cases} U_{\max} & \text{if } u_k > U_{\max} \\ u_k & \text{if } U_{\min} \le u_k \le U_{\max} \\ U_{\min} & \text{if } u_k < U_{\min} \end{cases}
$$

**Conditional Integration (Anti-Windup Clamping)**

When the command exceeds the physical limits, the actuator saturates and the feedback loop effectively opens. Without mitigation, persistent tracking error causes the integral accumulator $u_{i,k}$ to wind up to large values, inducing severe overshoot and lag.

To prevent windup without introducing an algebraic loop between $u_k$ and $u_{i,k}$, the update is split into a tentative step and a final clamped step (assuming $K_i > 0$):

1. Compute the tentative integral term, unconstrained output, and saturated output:

$$
\tilde{u}_{i,k} = u_{i,k-1} + K_i e_k \Delta t, \qquad \tilde{u}_k = u_{p,k} + \tilde{u}_{i,k} + u_{d,k}, \qquad \tilde{u}_{\text{sat},k} = \text{sat}(\tilde{u}_k)
$$

2. Freeze the integral accumulator if the tentative command saturates and the current error pushes deeper into saturation:

$$
u_{i,k} = \begin{cases} u_{i,k-1} & \text{if } (\tilde{u}_k \neq \tilde{u}_{\text{sat},k}) \text{ and } \left(\text{sgn}(e_k) = \text{sgn}(\tilde{u}_k - \tilde{u}_{\text{sat},k})\right) \\ \tilde{u}_{i,k} & \text{otherwise} \end{cases}
$$

3. Compute the final control command and apply actuator saturation:

$$
u_k = u_{p,k} + u_{i,k} + u_{d,k}, \qquad u_{\text{sat},k} = \text{sat}(u_k)
$$

Alternatively, under **Static Integrator Clamping**, the accumulated integral term is directly bounded to the actuator limits before forming $u_k$ and $u_{\text{sat},k}$:

$$
u_{i,k} = \max\left(U_{\min}, \, \min\left(U_{\max}, \, u_{i,k-1} + K_i e_k \Delta t\right)\right)
$$

---

### Numerical Integration (RK4)

Rather than relying on first order Forward Euler integration which has a per-step local truncation error of $\mathcal{O}(\Delta t^2)$, a global accumulated error of $\mathcal{O}(\Delta t)$, and can inject artificial energy into oscillatory systems the plant dynamics are propagated using the classical **4th-Order Runge-Kutta (RK4)** solver.

Assuming a Zero-Order Hold (ZOH) on the saturated control input $u_{\text{sat},k}$ across the time interval $[t_k, t_k + \Delta t]$, RK4 evaluates the state derivative $\mathbf{f}(\mathbf{x}, u_{\text{sat}})$ at four intermediate trial points:

$$
\mathbf{k}_1 = \mathbf{f}\left(\mathbf{x}_k, \, u_{\text{sat},k}\right)
$$

$$
\mathbf{k}_2 = \mathbf{f}\left(\mathbf{x}_k + \frac{\Delta t}{2}\mathbf{k}_1, \, u_{\text{sat},k}\right)
$$

$$
\mathbf{k}_3 = \mathbf{f}\left(\mathbf{x}_k + \frac{\Delta t}{2}\mathbf{k}_2, \, u_{\text{sat},k}\right)
$$

$$
\mathbf{k}_4 = \mathbf{f}\left(\mathbf{x}_k + \Delta t\mathbf{k}_3, \, u_{\text{sat},k}\right)
$$

The state vector at the next discrete timestep $t_{k+1} = t_k + \Delta t$ is computed via the weighted average of the four slopes:

$$
\mathbf{x}_{k+1} = \mathbf{x}_k + \frac{\Delta t}{6}\left(\mathbf{k}_1 + 2\mathbf{k}_2 + 2\mathbf{k}_3 + \mathbf{k}_4\right)
$$

This yields a local truncation error of $\mathcal{O}(\Delta t^5)$ and a global accumulated error of $\mathcal{O}(\Delta t^4)$, ensuring accurate open loop plant integration between ZOH control updates provided $\Delta t$ is small relative to both the plant time constant $m/b$ and the closed-loop controller bandwidth.
