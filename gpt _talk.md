background\_related\_works.tex

파일

problem\_formulation.tex

파일

\\subsection{Locomotion Contact Constraints} \\label{contact} Given a single contact point, let $c(q):\\mathbb{R}^{nq}\\rightarrow\\mathbb{R}^{3}$ map the configuration of the robot to the world coordinates of the contact point and let $J(q) = \\frac{\\partial c}{\\partial q}$. Our constraint restricts the x and y positions at adjacent knot points to be equal when in contact, letting the MPC controller choose where to place the contact. Assuming that the world frame has the contact height at z = 0, we have the following constraint for each contact point. \\begin{align} c(q\_{k+1}) - \\text{diag}(\\begin{bmatrix} 1 & 1 & 0\\end{bmatrix}) c(q\_k) = 0 \\end{align} The resulting linearized constraint is then as follows. \\begin{align} J\\Delta q\_{k+1} - \\text{diag}(\\begin{bmatrix} 1 & 1 & 0\\end{bmatrix})J\\Delta q\_k = 0. \\end{align} When not in contact, the constraint bounds are set to a lower bound of $(-\\infty, -\\infty, 0)$ and an upper bound of $(\\infty, \\infty, \\infty)$. 이게 뭔소린지 아예 모르겠어..

---

좋아, 하나씩 완전 바닥부터 뜯어보자.  
(사실 내용은 되게 전형적인 “발이 땅에 붙어있는(contact) 제약” 이야기야.)

---

## 1\. 세팅: c(q)c(q)랑 J(q)J(q)는 뭐야?

- $q \in \mathbb{R}^{n_q}$ : 로봇의 **관절각/자세를 전부 모아놓은 상태 벡터** (configuration).
- $c(q) : \mathbb{R}^{n_q} \to \mathbb{R}^3$ :  
	“이 configuration에서 **해당 접촉점(발끝 등)** 이 **월드 좌표계에서 어디에 있냐**?”를 주는 **forward kinematics** 함수.
	$$
	c(q) = 
	\begin{bmatrix}
	x(q) \\ y(q) \\ z(q)
	\end{bmatrix}
	\in \mathbb{R}^3
	$$
- $J(q) = \dfrac{\partial c}{\partial q}$ :  
	접촉점 위치를 configuration에 대해 미분한 것 → **contact Jacobian** (3× $n_q$ ).  
	작은 $\Delta q$ 에 대해
	$$
	c(q + \Delta q) \approx c(q) + J(q)\,\Delta q
	$$
	이런 1차 근사가 가능하다는 거.

---

## 2\. “인접 knot에서 x, y 같게”가 뭔 의미냐?

문장 요약:

> Our constraint restricts the x and y positions at adjacent knot points to be equal when in contact, letting the MPC controller choose where to place the contact.

해석하면,

- 우리는 시간 이산화된 시점들을 $k, k+1, k+2,\dots$ 라는 **knot point** 로 봄.
- 발이 **contact 상태** 일 때,  
	**서로 이웃한 두 시점 $k$ 와 $k+1$ 에서, 접촉점의 $x$ 와 $y$ 가 같도록** 강제한다.
	- 즉, contact 중에는 **수평면(x–y plane)에서 발이 미끄러지지 않는다** 는 non-slip 제약.
- 대신, **어디에 딱 찍어서 서 있을지는** 미리 정해주지 않고,  
	MPC가 전체 cost(에너지, 안정성, 목표 위치 등) 최소화 하면서  
	좋은 위치를 **스스로 결정** 하게 둠 → “letting the MPC controller choose where to place the contact”.

즉,

- “발이 한 번 ‘탁’ 찍히면,
- 그 contact가 유지되는 동안에는 **그 위치에서 안 미끄러지고 버텨라** ”
- “근데 그 위치가 어디인지는 네(MPC)가 알아서 정해라”  
	이런 개념.

---

## 3\. 이 식은 정확히 뭘 의미하냐?

원 제약:

조금 정돈하면,

$$
\text{diag}(\begin{bmatrix}1 & 1 & 0\end{bmatrix})
=
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & 0
\end{bmatrix}
$$

그리고

$$
c(q_k) = 
\begin{bmatrix}
x_k \\ y_k \\ z_k
\end{bmatrix},\quad 
c(q_{k+1}) =
\begin{bmatrix}
x_{k+1} \\ y_{k+1} \\ z_{k+1}
\end{bmatrix}
$$

그러면

$$
\text{diag}\big([1\ 1\ 0]\big) c(q_k)
=
\begin{bmatrix}
x_k \\ y_k \\ 0
\end{bmatrix}
$$

따라서 제약식은

$$
\begin{bmatrix}
x_{k+1} \\ y_{k+1} \\ z_{k+1}
\end{bmatrix}
-
\begin{bmatrix}
x_k \\ y_k \\ 0
\end{bmatrix}
= 0
$$

즉, 성분별로 쓰면

$$
\begin{cases}
x_{k+1} - x_k = 0 \\
y_{k+1} - y_k = 0 \\
z_{k+1} - 0 = 0
\end{cases}
\quad\Rightarrow\quad
\begin{cases}
x_{k+1} = x_k \\
y_{k+1} = y_k \\
z_{k+1} = 0
\end{cases}
$$

**해석:**

1. $x_{k+1} = x_k$ : 수평 x방향으로 **발이 안 움직인다**
2. $y_{k+1} = y_k$ : 수평 y방향으로 **발이 안 움직인다**  
	→ **수평면에서 스치거나 미끄러지지 않음** (no-slip)
3. $z_{k+1} = 0$ : 접촉점의 높이는 **지면 높이(=0)** 에 있어야 한다  
	→ **발이 땅(월드 z=0 plane)에 붙어있다** 는 의미

여기서 “Assuming that the world frame has the contact height at z = 0”  
→ \*\*“지면이 z=0인 월드 좌표계”\*\*라고 두겠다는 가정.

그래서 한 줄로 말하면:

> contact 일 때,
> 
> - 발의 x,y는 시간 $k$ 와 $k+1$ 사이에 그대로,
> - 그리고 발의 z는 지면 높이(0)에 있어라.

---

## 4\. 그럼 왜 “MPC가 contact 위치를 선택하게 둔다”는 거야?

중요한 포인트:

- 이 제약식 어디에도 “x는 몇 m, y는 몇 m” 이런 **고정된 숫자** 는 없다.
- $x_k, y_k$ 자체가 **결정변수 $q_k$** 에 의해 결정된다.
- 제약은 그저 “contact가 유지되는 동안 x,y가 **서로 같게만** 하라”는 것.

즉,

- 첫 contact 시점에서 발이 어디에 착지할지는  
	최적화 변수 $q$ 를 따라 자동으로 정해지고,
- 그다음 contact가 유지되는 동안에는 “방금 정한 위치에서 계속 버텨”.

→ 이게 바로 “letting MPC choose where to place the contact”.

---

## 5\. Linearized constraint는 왜 이렇게 되는 거야?

원식:

$$
c(q_{k+1}) - \text{diag}([1\ 1\ 0])\,c(q_k) = 0
$$

MPC/QP/SDQP 같은 데서는 보통 **선형 제약** 을 쓰고 싶으니까,  
현재 nominal trajectory $\bar q_k, \bar q_{k+1}$ 주변에서 1차 근사를 한다고 보면,

$$
c(q_{k+1}) \approx c(\bar q_{k+1}) + J(\bar q_{k+1}) \Delta q_{k+1}
$$
 
$$
c(q_k) \approx c(\bar q_{k}) + J(\bar q_{k}) \Delta q_{k}
$$

그래서,

$$
c(q_{k+1}) - \text{diag}([1\ 1\ 0])\,c(q_k) \approx
[c(\bar q_{k+1}) - \text{diag}([1\ 1\ 0]) c(\bar q_k)]
+ J_{k+1} \Delta q_{k+1}
- \text{diag}([1\ 1\ 0]) J_k \Delta q_k
$$

여기서 첫 괄호 $[c(\bar q_{k+1}) - \dots]$ 는  
이미 이전 iterate에서의 제약 위반량이고,  
이를 상수 term으로 넘기고 나면 **변수에 대한 선형 부분만** 남는다:

논문에서는 이렇게 constant term은 생략하고  
“linearized constraint는 이런 형태다”라고만 써 둔 것.

---

## 6\. “When not in contact … bounds” 이건 또 뭐야?

마지막 문장:

> When not in contact, the constraint bounds are set to a lower bound of $(-\infty, -\infty, 0)$ and an upper bound of $(\infty, \infty, \infty)$ .

이건 이 제약을 실제로는 **부등식 형태** 로 다루고 있다는 뜻이야.  
예를 들어

$$
\ell \le c(q_{k+1}) - \text{diag}([1\ 1\ 0])c(q_k) \le u
$$

이렇게 두는데,

- **contact일 때**:  
	완전 equality 강제 → $\ell = u = (0,0,0)$
- \*\*not in contact (swing)\*\*일 때:  
	말 그대로 “contact 제약을 풀어준다”

그런데 **지면 관통은 막아야** 하니까 보통

- $x, y$ 방향에는 제약 없어도 되고 → 아래/위 bound 전부 무한대
- $z$ 방향은 **지면보다 아래로는 못 가게** 하고 싶음 → $z \ge 0$

그래서

$$
\ell = (-\infty, -\infty, 0), \quad
u = (\infty, \infty, \infty)
$$

이렇게 두면,

- 첫 두 성분(x,y)은 완전 free.
- 세 번째 성분(z 관련)은
	$$
	0 \le [c(q_{k+1}) - \text{diag}([1\ 1\ 0]) c(q_k)]_z \le \infty
	$$
	가 되는데, 보통 모델링에 따라 이게 “z ≥ 0” 같은 지면 비침투 제약으로 해석되거나, 추가적인 형태와 함께 쓰인다.

핵심 요약:

- **contact 모드**: 발이 땅에 붙어 있고 안 미끄러지게 → equality 제약
- **swing 모드**: x,y는 자유, z는 땅 아래로 안 내려가게만 → 부등식 제약

---

## 7\. 한 줄 요약

**이 subsection 전체가 말하는 건:**

> “한 contact point(발끝)에 대해,
> 
> - contact 중에는 인접 시간 스텝에서 그 발의 x,y가 같고 (미끄러지지 않음),
> - z는 땅 높이 0에 있어라 (땅에 붙어 있음).
> - 이 제약을 Jacobian을 이용해 선형화해서 MPC에서 쓰고,
> - contact가 아닐 땐 이 equality를 풀어주고 단지 z ≥ 0 같은 지면 제약만 남긴다.
> - contact 위치 (x,y)는 사전에 고정하는 게 아니라, 최적화가 스스로 결정한다.”

---

혹시

- “왜 diag(\[1 1 0\])로 쓰는지”
- “이걸 내 OCP/QP 포맷으로 어떻게 넣는지”
- “내가 쓰는 multiple shooting / DDP 구조에서는 어떻게 바꿔써야 하는지”

같은 것도 궁금하면, 너가 지금 쓰는 포맷(예: $z = [x_1, u_1, \dots, x_N]$ ) 기준으로 식을 다시 써 줄게.

---

여기서 가운데와 세번쨰 그림에 대해 수학적으로 어떻게 legged robot mpc가 구성되는지 math ocp formulation 해줄 수 있어?

---

좋아, 이 그림 기준으로 \*\*가운데(킨다이내믹 컨택 플래너)\*\*랑 \*\*오른쪽(Whole-Body MPC)\*\*가 각각 어떤 OCP(MPC)로 생각되면 되는지 수학적으로 정리해볼게.  
(완전 일반적인 legged-robot notation으로 쓸게, 그대로 논문에 넣을 수 있게 LaTeX로.)

---

## 1\. 가운데: Kinodynamic Contact Planner + Whole-Body Control

여기서는

- **MPC는 “킨다이내믹(centroidal) contact planner”** 쪽에 있음 (긴 horizon, 낮은 주기)
- Whole-Body Control은 그냥 **토크 QP 추종기** (짧은 horizon 또는 거의 1-step)

### 1.1 상태 / 입력

킨다이내믹 MPC는 보통 **CoM + 각모멘트 기반 centroidal 모델** 을 쓴다고 보면 돼.

- CoM 상태
	$$
	x_k^c =
	\begin{bmatrix}
	  c_k \\ \dot c_k \\ h_k
	\end{bmatrix}
	\in \mathbb{R}^9
	$$
	- $c_k \in \mathbb{R}^3$ : CoM 위치
	- $\dot c_k \in \mathbb{R}^3$ : CoM 속도
	- $h_k \in \mathbb{R}^3$ : CoM 기준 각운동량
- 입력 (또는 결정변수):
	- 각 발 $i \in \mathcal{F}$ 에 대해
		$$
		f_{i,k} \in \mathbb{R}^3 \quad\text{(지면 반발력, GRF)}
		$$
		 
		$$
		p_{i,k} \in \mathbb{R}^3 \quad\text{(발 접촉점 위치)}
		$$
		 
		$$
		\sigma_{i,k} \in \{0,1\} \quad\text{(stance/swing 모드 변수, 선택적으로 사용)}
		$$
	실제 구현에서는 $\sigma_{i,k}$ 를 binary-MIP로 두거나, relax 해서 $[0,1]$ continuous로 쓰기도 함.

### 1.2 킨다이내믹(centroidal) dynamics

연속 시간 centroidal dynamics를 오일러로 이산화하면 예를 들어:

$$
\begin{aligned}
c_{k+1} &= c_k + \Delta t\, \dot c_k,\\
\dot c_{k+1} &= \dot c_k + \Delta t\left(
  \frac{1}{m}\sum_{i\in\mathcal{F}} f_{i,k} + g
\right),\\
h_{k+1} &= h_k + \Delta t \sum_{i\in\mathcal{F}} (p_{i,k} - c_k) \times f_{i,k},
\end{aligned}
$$

이걸 통합해서

$$
x_{k+1}^c = f_c(x_k^c, f_k, p_k)
$$

라고 쓰면 돼.

### 1.3 제약 (contact / friction / reachability)

- **지면 비침투 & 단측(contact unilaterality)**  
	각 발의 normal 방향을 $n$ 이라 하면
	$$
	f_{i,k}^\top n \ge 0
	$$
- **마찰원뿔** (Coulomb cone, polyhedral 근사도 가능)
	$$
	\|f_{i,k}^{\text{tan}}\|_2 \le \mu_i\, f_{i,k}^\top n
	$$
- **발 위치가 contact patch 안**  
	(terrain contact planner가 준 patch $\mathcal{P}_{i,j}$ 내)
	$$
	p_{i,k} \in \mathcal{P}_{i,k} \subset \mathbb{R}^3
	$$
- **모드에 따른 힘 on/off (선택)**
	$$
	\sigma_{i,k} = 0 \Rightarrow f_{i,k} = 0,\qquad
	\sigma_{i,k} = 1 \Rightarrow p_{i,k}\in\mathcal{P}_{i,k}
	$$

### 1.4 비용함수

긴 horizon $N_c$ 에 대해, CoM reference(예: 원하는 속도, 높이)를 따라가도록:

$$
\begin{aligned}
\min_{\{x_k^c,f_k,p_k,\sigma_k\}} \quad
& \sum_{k=0}^{N_c-1}
\Big(
\|c_k - c_k^{\mathrm{ref}}\|_{Q_c}^2
+ \|\dot c_k - \dot c_k^{\mathrm{ref}}\|_{Q_v}^2
+ \|h_k\|_{Q_h}^2
+ \sum_{i\in\mathcal{F}}\|f_{i,k}\|_{R_f}^2
\Big) \\
&\quad + \|c_{N_c} - c_{N_c}^{\mathrm{ref}}\|_{Q_f}^2
\end{aligned}
$$

### 1.5 전체 OCP (가운데 구조의 “킨다이내믹 MPC”)

$$
\begin{aligned}
\min_{\{x_k^c,f_k,p_k,\sigma_k\}} \quad
& J_c\\
\text{s.t.}\quad
& x_{k+1}^c = f_c(x_k^c,f_k,p_k), \qquad k=0,\dots,N_c-1,\\
& p_{i,k} \in \mathcal{P}_{i,k},\quad i\in\mathcal{F},\\
& f_{i,k} \in \mathcal{K}_i(p_{i,k}) \quad\text{(마찰원뿔, 단측)},\\
& \sigma_{i,k}\in\{0,1\} \text{ (선택)},\\
& x_0^c = \hat x^c(t),
\end{aligned}
$$

여기서 $\mathcal{K}_i(\cdot)$ 는 해당 foot의 contact-wrench feasible set.

이걸 **긴 horizon, 낮은 주기** 로 풀어서  
“contacts & CoM traj.”를 내보내고,

Whole-Body Control은

- full robot 상태 $(q,v)$ ,
- 위에서 나온 $c_k^{\mathrm{ref}}, p_{i,k}^{\mathrm{ref}}, f_{i,k}^{\mathrm{ref}}$  
	를 따라가도록 1-step QP로 토크 $\tau$ 를 뽑는 구조라고 보면 됨.

---

## 2\. 오른쪽: Contact Planner + Whole-Body MPC

오른쪽은

- **contact planner는 순수 기구학(kinematic)** 수준에서 “어느 발이 어디에 언제 닿을지”만 줌
- 그 다음 **MPC 자체가 full rigid-body + contact dynamics** 를 다 보는 **Whole-Body MPC**.

여기서는 진짜 OCP의 상태가 **로봇 전신 상태** 가 됨.

### 2.1 상태 / 입력

- 상태
	$$
	x_k =
	\begin{bmatrix}
	q_k \\ v_k
	\end{bmatrix}
	\in \mathbb{R}^{2n_q}
	$$
	- $q_k$ : generalized coordinates (base pose + joint angles)
	- $v_k$ : generalized velocities
- 결정변수
	- joint torques $\tau_k\in\mathbb{R}^{n_\tau}$
	- 접촉력(또는 wrench) $\lambda_{k}$  
		(모든 stance 발의 GRF를 모아서)

### 2.2 다물체 + contact dynamics (이산화)

연속시간 식:

$$
\begin{aligned}
M(q)\dot v + h(q,v) &= S^\top \tau + J_c(q)^\top \lambda,\\
\dot q &= v,
\end{aligned}
$$
- $M(q)$ : 관성행렬
- $h(q,v)$ : 코리올리/중력 등
- $S$ : actuated joint 선택 행렬
- $J_c(q)$ : stance 발 contact Jacobian
- $\lambda$ : contact wrench (모든 발)

이를 forward Euler로 이산화하면:

$$
\begin{aligned}
q_{k+1} &= q_k + \Delta t\, v_k,\\
M(q_k)\frac{v_{k+1}-v_k}{\Delta t} + h(q_k,v_k)
&= S^\top \tau_k + J_c(q_k)^\top \lambda_k.
\end{aligned}
$$

\=> 이걸 $x_{k+1} = f_{\text{wb}}(x_k,\tau_k,\lambda_k)$ 로 묶어 쓸 수 있음.

### 2.3 contact / torque / joint 제약

Contact planner가 이미 **시간별 stance/swing 패턴** 과  
각 발 patch $\mathcal{P}_{i,k}$ 를 줬다고 하면,

- stance foot $j \in \mathcal{S}_k$ 에 대해서
	- holonomic 제약 (발이 지면에 붙어 있게)
		$$
		c_j(q_k) = \bar p_{j,k}\in\mathcal{P}_{j,k},
		$$
		여기서 $c_j(q)$ 는 발 위치 FK.
- 마찰 제약 (각 stance foot 힘 $\lambda_{j,k}$ )
	$$
	\lambda_{j,k} \in \mathcal{K}_j 
	\quad\text{(마찰원뿔, 단측)}
	$$
- swing foot $j \notin \mathcal{S}_k$ 에 대해서는
	$$
	\lambda_{j,k} = 0,
	$$
	필요하다면 swing reference 궤적 추종 term을 비용에 넣어줌.
- 토크/조인트 한계:
	$$
	\tau_{\min} \le \tau_k \le \tau_{\max},
	\qquad
	q_{\min} \le q_k \le q_{\max}.
	$$

### 2.4 비용함수

예를 들어 $N_{\text{wb}}$ horizon 동안 전신 상태/토크를적게 쓰는 MPC:

$$
\begin{aligned}
\min_{\{x_k,\tau_k,\lambda_k\}} \quad
& \sum_{k=0}^{N_{\text{wb}}-1}
\Big(
\|q_k - q_k^{\mathrm{ref}}\|_{Q_q}^2
+
\|v_k - v_k^{\mathrm{ref}}\|_{Q_v}^2
+
\|\tau_k\|_{R_\tau}^2
\Big)
+
\|q_{N_{\text{wb}}} - q_{N_{\text{wb}}}^{\mathrm{ref}}\|_{Q_f}^2.
\end{aligned}
$$

여기서 reference는 보통

- 상체/CoM 궤적,
- contact planner가 준 발 위치/타이밍,
- 원하는 진행 속도  
	같은 걸 inverse kinematics/centroidal 역해석으로 만들어서 사용.

### 2.5 전체 OCP (오른쪽 구조의 Whole-Body MPC)

$$
\begin{aligned}
\min_{\{x_k,\tau_k,\lambda_k\}} \quad
& J_{\text{wb}} \\
\text{s.t.}\quad
& q_{k+1} = q_k + \Delta t\, v_k, \\
& M(q_k)\frac{v_{k+1}-v_k}{\Delta t} + h(q_k,v_k)
   = S^\top \tau_k + J_c(q_k)^\top \lambda_k, \\
& c_j(q_k) = \bar p_{j,k}, \quad j\in\mathcal{S}_k\quad\text{(stance foot holonomic)},\\
& \lambda_{j,k} \in \mathcal{K}_j, \quad j\in\mathcal{S}_k,\\
& \lambda_{j,k} = 0, \quad j\notin\mathcal{S}_k,\\
& \tau_{\min} \le \tau_k \le \tau_{\max},\\
& q_{\min} \le q_k \le q_{\max},\\
& x_0 = \hat x(t).
\end{aligned}
$$

이게 **오른쪽 붉은 블록 구조** 가 의미하는 “Whole-Body MPC”를 수학적으로 쓴 형태라고 보면 돼.  
(stance/swing 패턴과 contact patch는 위쪽 Contact Planner에서 와서 파라미터처럼 들어가고, MPC는 full model + contact까지 다 보고 토크를 직접 최적화.)

---

### 정리해서 비교하자면

- **가운데 (Kinodynamic Contact Planner + WBC)**
	- MPC는 **CoM/centroidal 수준**
	- 결정변수: CoM 상태, contact force, 발 위치(및 모드)
	- 출력: “contacts & CoM traj.”
	- WBC는 그걸 **1-step QP** 로 추종해서 토크 생성
- **오른쪽 (Contact Planner + Whole-Body MPC)**
	- MPC가 **full robot state + contact dynamics** 를 직접 최적화
	- contact planner는 **contact patch / 타이밍만 제공**
	- MPC에서 joint state, 토크, contact force를 동시에 최적화 → 바로 actuator torque 출력

원하면, 네가 지금 쓰고 있는 notation (예: multi-phase OCP, $z=[x_1,u_1,\dots,x_N]$ ) 에 맞춰서 이 두 구조를 **한 프레임워크 안에서** 다시 써 줄 수도 있어.

---

\\title{ Variational Contact-Implicit Trajectory Optimization } \\author{ Zachary Manchester and Scott Kuindersma } \\begin{abstract} Contact constraints arise naturally in many robot planning problems. In recent years, a variety of contact-implicit trajectory optimization algorithms have been developed that avoid the pitfalls of mode pre-specification by simultaneously optimizing state, input, and contact force trajectories. However, their reliance on first-order integrators leads to a linear tradeoff between optimization problem size and plan accuracy. To address this limitation, we propose a new family of trajectory optimization algorithms that leverage ideas from discrete variational mechanics to derive higher-order generalizations of the classic time-stepping method of Stewart and Trinkle. By using these dynamics formulations as constraints in direct trajectory optimization algorithms, it is possible to perform contact-implicit trajectory optimization with significantly higher accuracy. For concreteness, we derive a second-order method and evaluate it using several simulated rigid body systems including an underactuated biped and a quadruped. \\end{abstract} \\section\*{1 Introduction} Trajectory optimization algorithms comprise a powerful collection of methods for planning motions of nonlinear dynamical systems \[3\]. Generally speaking, these algorithms aim to find an input trajectory that minimizes a cost function subject to a set of constraints on the system's states and inputs. Trajectory optimization has a long history of successful application to systems with smooth dynamics. However, many robotic systems experience discontinuous frictional contact with the en- \\footnotetext{ Zachary Manchester Harvard University, 60 Oxford St. Cambridge, MA 02138. e-mail: zacmanchester@ stanford.edu Scott Kuindersma Harvard University, 33 Oxford St. Cambridge, MA 02138. e-mail: scottk@seas.harvard. edu } vironment as an essential part of their routine operation. The non-smooth dynamics encountered in these situations pose significant challenges. A popular approach for handling contact events is to use a hybrid system model that explicitly accounts for discontinuities \[22\]. However, contact mode sequences must then be pre-specified by the user or generated by a higher-level heuristic planner. This approach can work quite well for systems with a small number of contacts \[6, 15, 24, 23, 28\]. Unfortunately, for more complex systems, the number of modes grows exponentially with the number of contact constraints, making mode sequence pre-specification computationally impractical. Recently, an alternative approach has emerged in which state, input, and contact force trajectories are simultaneously optimized \[21, 16, 26\]. These so-called contact-implicit trajectory optimization methods can synthesize motions without \\(a\\) priori specification of the contact mode sequence. However, current state-of-the-art algorithms rely on first-order discretizations of the dynamics constraints, severely limiting accuracy and closed-loop trajectory tracking performance \[28, 22\]. To overcome the accuracy limitations of current algorithms, we propose a new family of variational contact-implicit methods that combine ideas from discrete mechanics with the complementarity formulation of rigid body contact to achieve higher-order integration accuracy. For simplicity and concreteness, we provide an explicit derivation of a second-order method. However, the mathematical tools used are general, and can be applied to derive integrators of arbitrary order. The remainder of the paper is organized as follows: Section 2 provides a summary of related work on trajectory optimization through contact. Section 3 then gives a brief review of some important concepts from both classical variational mechanics and discrete mechanics. Section 4 derives the new variational rigid body time-stepping scheme, and Section 5 introduces a direct trajectory optimization algorithm built around these dynamics. Several examples that demonstrate the performance of the new algorithm are then presented in Section 6. Finally, we summarize our findings in Section 7. \\section\*{2 Related Work} In spite of their limitations, hybrid trajectory optimization algorithms that rely on a pre-specified contact mode sequence have had a number of notable successes. For example, hybrid multiple-shooting algorithms have been used to find open-loop stable walking trajectories for a two-dimensional model of a humanoid \[15\] and to study the energetics of quadrupedal locomotion \[23\]. Hybrid collocation methods with third-order integration accuracy have also been demonstrated on a full-body model of a humanoid \[22\]. Much of the recent work on contact-implicit methods has focused on approximation schemes to smooth discontinuities. Several authors have developed indirect trajectory optimization algorithms based on differential dynamic programming (DDP) \[14\] that apply a smoothing function to the contact constraints \[26\], model contact forces with nonlinear springs and dampers \[10\], or penalize constraint violations in the objective function \[27, 11\]. The penalty approach has also been applied in direct trajectory optimization methods \[16\]. These algorithms have been used to plan motions for quadrupeds \[11, 10\] and simplified humanoids \[27, 26, 16\] in simulation. The previous work most closely related to the present paper is that of Posa, Cantu, and Tedrake \[21\]. Their algorithm attempts to accurately capture discontinuous rigid-body physics by relying on the "time-stepping" linear complementarity formulation of Stewart and Trinkle \[25, 2\]. The essential idea behind time-stepping methods is to apply a first-order semi-implicit Euler discretization to the dynamics, \\\[ \\begin{gathered} M\\left(q\_{k}\\right)\\left(v\_{k+1}-v\_{k}\\right)=h\\left(B\\left(q\_{k}\\right) u\_{k}+N\\left(q\_{k}\\right)^{T} \\gamma\_{k}-C\\left(q\_{k}, v\_{k+1}\\right)\\right) \\\\ q\_{k+1}=q\_{k}+h v\_{k+1} \\end{gathered} \\\] where \\(k\\) is a time index; \\(q, v, u\\), and \\(\\gamma\\) are configurations, velocities, control inputs, and normal contact impulses acting over a timestep of length \\(h\\), respectively; \\(M\\) is the system's mass matrix; \\(B\\) and \\(N^{T}\\) are the Jacobians mapping control inputs and normal contact forces into generalized coordinates; and \\(C\\) includes Coriolis and potential terms. We have temporarily ignored the tangental (friction) component of the contact force for clarity, but it is discussed extensively in Section 4.2. For the normal component, we have the following constraints: \\\[ \\begin{gathered} \\gamma\_{k} \\geq 0 \\\\ \\phi\\left(q\_{k+1}\\right) \\geq 0 \\\\ \\gamma\_{k} \\phi\\left(q\_{k+1}\\right)=0 \\end{gathered} \\\] where \\(\\phi(q)\\) is a function that returns the signed distance between closest points on bodies. In words, the conditions in equation (2) specify that normal forces can only push bodies apart (not pull them together), that bodies cannot interpenetrate, and that contact forces can only be non-zero when bodies are in contact. The combination of (1) and (2) forms a linear complementarity problem (LCP) that can be solved efficiently \[2\]. However, this formulation depends crucially on the particular choice of first-order discretization used in (1). While it may be possible to apply a higher-order discretization scheme in an ad hoc way, it is not obvious how to do so while still satisfying the contact constraints. To overcome this, the next few sections introduce a set of mathematical tools based on discrete mechanics \[13\] for systematically deriving time-stepping methods with any desired order of integration accuracy. Previous authors have used discrete mechanics, together with trajectory optimization, to plan motions for systems with smooth dynamics - an idea known as Discrete Mechanics and Optimal Control (DMOC) \[9\]. Hybrid DMOC methods have also been used to optimize bipedal walking gaits with pre-specified contact mode sequences \[20\]. \\section\*{3 Preliminaries} This section reviews some classical results from variational mechanics, as well as some more recent results from discrete mechanics. \\subsection\*{3.1 Lagrange-D'Alembert Principle} Our starting point is the Lagrange-D'Alembert principle, which is the integral form of D'Alembert's principle of virtual work \[12\], and can also be thought of as a modification of Hamilton's principle of least action to accommodate external forces: \\\[ \\delta \\int\_{t\_{0}}^{t\_{f}} \\mathscr{L}(q, \\dot{q}) d t+\\int\_{t\_{0}}^{t\_{f}} F \\cdot \\delta q d t=0 \\\] We use \\(\\mathscr{L}\\) to denote the system's Lagrangian, \\(F\\) to denote a generalized force, and \\(\\delta\\) to indicate a variation. Equation (3) describes a boundary-value problem in which a trajectory \\(q(t)\\) is sought given fixed end points \\(q\\left(t\_{0}\\right)\\) and \\(q\\left(t\_{f}\\right)\\). We now review the steps used to derive the classical forced Euler-Lagrange equation from (3). Carrying out the variational derivative results in, \\\[ \\int\_{t\_{0}}^{t\_{f}} D\_{1} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta q+D\_{2} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta \\dot{q} d t+\\int\_{t\_{0}}^{t\_{f}} F \\cdot \\delta q d t=0 \\\] where we have used the slot derivative \\(D\_{i}\\) to indicate partial differentiation with respect to a function's \\(i^{\\text {th }}\\) argument. The next step is to eliminate \\(\\delta \\dot{q}\\) by performing an integration by parts: \\\[ \\begin{aligned} \\int\_{t\_{0}}^{t\_{f}} D\_{1} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta q-\\frac{d}{d t} D\_{2} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta q d t+\\int\_{t\_{0}}^{t\_{f}} F \\cdot \\delta q d t & \\\\ & +D\_{2} \\mathscr{L}\\left(q\\left(t\_{f}\\right), \\dot{q}\\left(t\_{f}\\right)\\right) \\cdot \\delta q\\left(t\_{f}\\right)-D\_{2} \\mathscr{L}\\left(q\\left(t\_{0}\\right), \\dot{q}\\left(t\_{0}\\right)\\right) \\cdot \\delta q\\left(t\_{0}\\right)=0 \\end{aligned} \\\] The fact that the end points \\(q\\left(t\_{0}\\right)\\) and \\(q\\left(t\_{f}\\right)\\) of the boundary value problem are fixed, and thus \\(\\delta q\\left(t\_{0}\\right)=\\delta q\\left(t\_{f}\\right)=0\\), can be used to eliminate the last two terms in (5): \\\[ \\int\_{t\_{0}}^{t\_{f}} D\_{1} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta q-\\frac{d}{d t} D\_{2} \\mathscr{L}(q, \\dot{q}) \\cdot \\delta q d t+\\int\_{t\_{0}}^{t\_{f}} F \\cdot \\delta q d t=0 \\\] Finally, recognizing that equation (6) must hold for all variations \\(\\delta q\\), we arrive at the forced Euler-Lagrange equation: \\\[ \\frac{d}{d t} D\_{2} \\mathscr{L}(q, \\dot{q})-D\_{1} \\mathscr{L}(q, \\dot{q})=F \\\] \\subsection\*{3.2 Discrete Mechanics} Discrete mechanics encompasses a set of mathematical tools for deriving specialized numerical integrators for mechanical systems. These so-called variational integrators have many advantages over traditional Runge-Kutta schemes, including realistic long-term energy and momentum behavior \[13\] (although this is not our primary focus). The general strategy behind discrete mechanics is to approximate the integrals in (3) with a quadrature rule before taking variations. We begin by breaking those integrals into \\(N\\) smaller pieces, \\\[ \\delta \\sum\_{k=0}^{N-1} \\int\_{t\_{k}}^{t\_{k+1}} \\mathscr{L}(q, \\dot{q}) d t+\\sum\_{k=0}^{N-1} \\int\_{t\_{k}}^{t\_{k+1}} F(q, \\dot{q}) \\cdot \\delta q d t=0 \\\] where \\(t\_{k}=t\_{0}+k h\\) and \\(h\\) is a small timestep. Each short integral in equation (8) is then approximated. For simplicity and concreteness, we will use the midpoint rule: \\\[ \\begin{aligned} \\delta \\sum\_{k=0}^{N-1} h \\mathscr{L}\\left(\\frac{q\_{k}+q\_{k+1}}{2}\\right. & \\left., \\frac{q\_{k+1}-q\_{k}}{h}\\right) \\\\ & +\\sum\_{k=0}^{N-1} \\frac{h}{2} F\\left(\\frac{q\_{k}+q\_{k+1}}{2}, \\frac{q\_{k+1}-q\_{k}}{h}\\right) \\cdot\\left(\\delta q\_{k}+\\delta q\_{k+1}\\right)=0. \\end{aligned} \\\] Equation (9) can be written more compactly as, \\\[ \\delta \\sum\_{k=0}^{N-1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right)+\\sum\_{k=0}^{N-1} \\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\cdot\\left(\\delta q\_{k}+\\delta q\_{k+1}\\right)=0, \\\] where \\(\\mathscr{L}\_{d}\\) is the discrete Lagrangian, \\\[ \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right)=h \\mathscr{L}\\left(\\frac{q\_{k}+q\_{k+1}}{2}, \\frac{q\_{k+1}-q\_{k}}{h}\\right), \\\] and \\(F\_{d}\\) is the discrete generalized force, \\\[ F\_{d}\\left(q\_{k}, q\_{k+1}\\right)=h F\\left(\\frac{q\_{k}+q\_{k+1}}{2}, \\frac{q\_{k+1}-q\_{k}}{h}\\right). \\\] Note that the definitions of the discrete Lagrangian and discrete generalized force depend on our choice of quadrature rule \[13\]. We now carry out the variational derivative in (10): \\\[ \\begin{aligned} \\sum\_{k=0}^{N-1} D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\cdot \\delta q\_{k}+D\_{2} & \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\cdot \\delta q\_{k+1} \\\\ & +\\sum\_{k=0}^{N-1} \\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\cdot\\left(\\delta q\_{k}+\\delta q\_{k+1}\\right)=0 \\end{aligned} \\\] Paralleling the derivation of the classical Euler-Lagrange equation in the previous section, we perform a "discrete integration by parts" to line up the time indices of the \\(\\delta q\\) terms. This amounts to a simple index manipulation trick: \\\[ \\begin{aligned} & D\_{1} \\mathscr{L}\_{d}\\left(q\_{0}, q\_{1}\\right) \\delta q\_{0}+\\frac{1}{2} F\_{d}\\left(q\_{0}, q\_{1}\\right) \\cdot \\delta q\_{0} \\\\ + & \\sum\_{k=1}^{N-1}\\left(D\_{2} \\mathscr{L}\_{d}\\left(q\_{k-1}, q\_{k}\\right)+D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right)\\right) \\cdot \\delta q\_{k} \\\\ & +D\_{2} \\mathscr{L}\_{d}\\left(q\_{N-1}, q\_{N}\\right) \\delta q\_{N}+\\frac{1}{2} F\_{d}\\left(q\_{N-1}, q\_{N}\\right) \\cdot \\delta q\_{N}=0 \\end{aligned} \\\] As in the continuous case, the endpoints \\(q\_{0}\\) and \\(q\_{N}\\) are fixed. As a result, \\(\\delta q\_{0}= \\delta q\_{N}=0\\), and the first and last terms in (14) can be eliminated: \\\[ \\begin{aligned} \\sum\_{k=1}^{N-1}\\left(D\_{2} \\mathscr{L}\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\right. & D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\\\ & \\left.+\\frac{1}{2} F\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right)\\right) \\cdot \\delta q\_{k}=0 \\end{aligned} \\\] Finally, using the fact that equation (15) must hold for all variations \\(\\delta q\_{k}\\), we arrive at the following discrete-time version of the forced Euler-Lagrange equation: \\\[ D\_{2} \\mathscr{L}\_{d}\\left(q\_{k-1}, q\_{k}\\right)+D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right)=0 \\\] Equation (16) can be used to simulate the dynamics of a mechanical system by inserting values for \\(q\_{k-1}\\) and \\(q\_{k}\\) and solving for \\(q\_{k+1}\\). In fact, it is equivalent to the implicit midpoint method. In general, the order of accuracy of a variational integrator is equal to the order of accuracy of the quadrature rule used in its construction \[13\]. Since the midpoint rule has a global error of \\(O\\left(h^{2}\\right)\\), an integrator based on (16) inherits this second-order accuracy. Variational integrators of any desired order can be derived by simply choosing an appropriate quadrature rule \[19\]. \\section\*{4 Variational Time-Stepping Methods} Time-stepping methods for simulating rigid body dynamics with contact were first proposed by Stewart and Trinkle \[25\]. The essential idea is to deal with the discon- tinuities that occur during rigid body impacts by formulating the dynamics at the level of impulses and velocities, rather than forces and accelerations. The contact impulse produced during a timestep is computed, together with the next state, by solving a constrained optimization problem. Since variational integrators like (16) are also formulated in terms of impulses and avoid direct computation of forces and accelerations, they are a natural choice for handling rigid body contact dynamics. In this section, we derive a time-stepping method with second-order integration accuracy using ideas from discrete mechanics. We treat only the case of perfectly inelastic collisions, however extension to the elastic case is possible along the same lines used in existing time-stepping schemes \[2\]. \\subsection\*{4.1 Interpenetration and Complementarity} Interpenetration must not occur between rigid bodies. Mathematically, this constraint can be expressed as an inequality, \\\[ \\phi(q) \\geq 0, \\\] where \\(\\phi(q)\\) is a vector-valued function that evaluates the signed distance between closest points on all pairs of bodies. To build a variational integrator that respects the interpenetration constraint, we add it to (10) with a corresponding Lagrange multiplier, \\(\\gamma\[13\]\\): \\\[ \\delta \\sum\_{k=0}^{N-1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right)+\\gamma\_{k}^{T} \\phi\\left(q\_{k+1}\\right)+\\sum\_{k=0}^{N-1} \\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\cdot\\left(\\delta q\_{k}+\\delta q\_{k+1}\\right)=0. \\\] Note the choice of time indices in the constraint term \\(\\gamma\_{k}^{T} \\phi\\left(q\_{k+1}\\right)\\) to indicate that a contact impulse during timestep \\(k\\) must be generated such that the next state satisfies the inequality \\(\\phi\\left(q\_{k+1}\\right) \\geq 0\\). Following the same steps used to derive equation (16) in the previous section, we find, \\\[ \\begin{aligned} D\_{2} \\mathscr{L}\_{d}\\left(q\_{k-1}, q\_{k}\\right) & +D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\\\ & +\\frac{1}{2} F\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right)+N\\left(q\_{k+1}\\right)^{T} \\gamma\_{k}=0 \\end{aligned} \\\] where \\(N(q)^{T}=(\\partial \\phi / \\partial q)^{T}\\) is the Jacobian mapping normal contact forces into generalized coordinates. In addition, solutions to (19) must satisfy the following conditions: \\\[ \\begin{aligned} \\gamma\_{k} & \\geq 0 \\\\ \\phi\\left(q\_{k+1}\\right) & \\geq 0 \\\\ \\gamma\_{k}^{T} \\phi\\left(q\_{k+1}\\right) & =0. \\end{aligned} \\\] The combination of (19) and (20) form the first-order necessary conditions, known as Karush-Kuhn-Tucker (KKT) conditions, for an inequality constrained optimization problem \[4\]. Physically, the Lagrange multiplier \\(\\gamma\_{k}\\) takes on the magnitude of the contact impulse in the normal direction. The three conditions in (20) are collectively known as a complementarity constraint. In addition to preventing interpenetration, they ensure that contact forces can only push bodies apart (not pull them together), and that contact forces can only act when bodies are in contact. Such constraints are commonly denoted using the following shorthand notation: \\\[ 0 \\leq \\gamma\_{k} \\perp \\phi\\left(q\_{k+1}\\right) \\geq 0. \\\] Intuitively, complementarity constraints express discontinuous "switching" behavior: only one variable or the other is allowed to be non-zero at a time. They are an inherent feature in many models of contact physics. \\subsection\*{4.2 Coulomb Friction} Coulomb friction exerts forces in the plane tangent to the contact surface between two bodies. It can be described by the Maximum Dissipation Principle \[17\], which states that friction forces instantaneously maximize the dissipation of kinetic energy. Mathematically, this can be written as, \\\[ \\begin{array}{ll} \\underset{b}{\\operatorname{minimize}} & \\dot{q}^{T} D^{T} b \\\\ \\text { subject to } & \\|b\\| \\leq \\mu \\gamma, \\end{array} \\\] where \\(b\\) is the friction force, \\(\\mu\\) is the friction coefficient, \\(D^{T}\\) is the Jacobian mapping tangential contact forces into generalized forces, and the constraint ensures that forces remain within the Coulomb friction cone. For computational reasons, it is standard in time-stepping methods to form an inner approximation to the friction cone using a polyhedron \[25, 2\]. For the special case of a pyramidal approximation, this is accomplished by defining a new friction vector \\(\\beta\\) with twice as many elements as \\(b\\), enforcing the constraint \\(\\beta \\geq 0\\), and forming a new Jacobian matrix: \\\[ P=\\left\[\\begin{array}{c} D \\\\ -D \\end{array}\\right\]. \\\] With this approximation, the optimization problem (22) becomes, \\\[ \\begin{array}{lc} \\underset{\\beta}{\\operatorname{minimize}} & \\dot{q}^{T} P^{T} \\beta \\\\ \\text { subject to } & \\mu \\gamma-e^{T} \\beta \\geq 0 \\\\ & \\beta \\geq 0 \\end{array} \\\] where \\(e\\) is a vector of ones. The set of first-order necessary conditions (KKT conditions) for an optimum of (24) are, \\\[ \\begin{aligned} P \\dot{q}+\\psi e-\\eta & =0 \\\\ \\beta, \\psi, \\eta & \\geq 0 \\\\ \\mu \\gamma-e^{T} \\beta & \\geq 0 \\\\ \\psi^{T}\\left(\\mu \\gamma-e^{T} \\beta\\right) & =0 \\\\ \\eta^{T} \\beta & =0 \\end{aligned} \\\] where \\(\\psi\\) and \\(\\eta\\) are Lagrange multipliers. In the more compact shorthand notation introduced in the previous subsection, these conditions can be rewritten as: \\\[ \\begin{gathered} P \\dot{q}+\\psi e-\\eta=0 \\\\ 0 \\leq \\psi \\perp\\left(\\mu \\gamma-e^{T} \\beta\\right) \\geq 0 \\\\ 0 \\leq \\eta \\perp \\beta \\geq 0 \\end{gathered} \\\] Physically, the Lagrange multiplier \\(\\psi\\) approximates the projection of the system's velocity onto the plane tangent to the contact manifold. The conditions in (26) ensure that the friction force will assume whatever value is necessary to prevent sliding when \\(\\psi=0\\), up to the boundary of the friction cone. In the sliding case, when \\(\\psi \\neq 0\\), the friction force will lie on the boundary of the friction cone. \\subsection\*{4.3 A Second-Order Variational Time-Stepping Method} We now build a complete time-stepping method by combining the results of sections 4.1 and 4.2 We first define a vector \\(\\lambda\\) that combines the normal and friction components of the contact impulse, \\\[ \\lambda=\\left\[\\begin{array}{l} \\gamma \\\\ \\beta \\end{array}\\right\], \\\] and the corresponding Jacobian matrix to map \\(\\lambda\\) into generalized coordinates: \\\[ J=\\left\[\\begin{array}{l} N \\\\ P \\end{array}\\right\] \\\] The discrete Euler-Lagrange dynamics can then be written as follows: \\\[ \\begin{aligned} D\_{2} \\mathscr{L}\_{d}\\left(q\_{k-1}, q\_{k}\\right)+ & D\_{1} \\mathscr{L}\_{d}\\left(q\_{k}, q\_{k+1}\\right) \\\\ & \\quad+\\frac{1}{2} F\_{d}\\left(q\_{k-1}, q\_{k}\\right)+\\frac{1}{2} F\_{d}\\left(q\_{k}, q\_{k+1}\\right)+J\\left(q\_{k+1}\\right)^{T} \\lambda\_{k}=0 \\end{aligned} \\\] The set of complementarity conditions derived in the previous subsections are used to determine \\(\\lambda\_{k}\\) in (29). Given \\(q\_{k-1}\\) and \\(q\_{k}\\), the following feasibility problem can be solved to find \\(\\lambda\_{k}\\) and \\(q\_{k+1}\\), \\\[ \\begin{array}{r} r\\left(h, q\_{k-1}, q\_{k}, q\_{k+1}, \\lambda\_{k}\\right)=0 \\\\ P\\left(q\_{k+1}\\right)\\left(\\frac{q\_{k+1}-q\_{k}}{h}\\right)+\\psi\_{k} e-\\eta\_{k}=0 \\\\ 0 \\leq\\left(\\mu \\gamma\_{k}-e^{T} \\beta\_{k}\\right) \\perp \\psi\_{k} \\geq 0 \\\\ 0 \\leq \\phi\\left(q\_{k+1}\\right) \\perp \\gamma\_{k} \\geq 0 \\\\ 0 \\leq \\beta\_{k} \\perp \\eta\_{k} \\geq 0 \\end{array} \\\] where \\(r\\left(h, q\_{k-1}, q\_{k}, q\_{k+1}, \\lambda\_{k}\\right)=0\\) refers to equation (29). \\section\*{5 Direct Trajectory Optimization} We now propose a direct trajectory optimization algorithm that uses the variational time-stepping scheme developed in the previous section as a set of dynamics constraints. Our strategy is to formulate the trajectory optimization problem as a nonlinear program (NLP) and to solve it using standard constrained optimization software. To ease the numerical difficulties associated with complementarity constraints, we apply a smoothing scheme similar to that used in \[7\]. The key idea is to relax the equality constraints in the three complementarity conditions in by replacing them with inequalities and introducing the slack variables \\(s\_{k}\\): \\\[ \\begin{aligned} r\\left(h, q\_{k-1}, q\_{k}, q\_{k+1}, \\lambda\_{k}\\right) & =0 \\\\ P\\left(q\_{k+1}\\right)\\left(\\frac{q\_{k+1}-q\_{k}}{h}\\right)+\\psi\_{k} e-\\eta\_{k} & =0 \\\\ \\lambda\_{k}, \\psi\_{k}, \\eta\_{k}, s\_{k} & \\geq 0 \\\\ \\phi\\left(q\_{k+1}\\right) & \\geq 0 \\\\ \\left(\\mu \\gamma\_{k}-e^{T} \\beta\_{k}\\right) & \\geq 0 \\\\ s\_{k}-\\eta\_{k}^{T} \\beta\_{k} & \\geq 0 \\\\ s\_{k}-\\gamma\_{k}^{T} \\phi\\left(q\_{k+1}\\right) & \\geq 0 \\\\ s\_{k}-\\psi\_{k}^{T}\\left(\\mu \\gamma\_{k}-e^{T} \\beta\_{k}\\right) & \\geq 0 \\end{aligned} \\\] Figure 1 illustrates the feasible regions for both the original "strict" complementarity constraints and the new relaxed complementarity constraints in (31). If the slack variables are reduced to zero, the two regions coincide. \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-11.jpg?height=385&width=488&top\_left\_y=524&top\_left\_x=799} \\captionsetup{labelformat=empty} \\caption{Fig. 1 Illustration of feasible regions for relaxed and strict complementarity constraints.} \\end{figure} Physically, the relaxed complementarity constraints allow contact forces to act at a non-zero distance from the contact manifold. This aids convergence, but we would ultimately like solutions that closely respect the true constraints. To encourage convergence of solutions towards strict satisfaction of the complementarity constraints, we augment the cost function with a term that penalizes \\(s\_{k}\\). The trajectory optimization algorithm can now be stated as the following NLP: \\\[ \\begin{array}{lr} \\underset{h, \\mathscr{Q}, \\mathscr{U}, \\mathscr{C}}{\\operatorname{minimize}} & J(h, \\mathscr{Q}, \\mathscr{U})+\\alpha \\sum\_{k=1}^{N-1} s\_{k} \\\\ \\text { subject to } & f\\left(h, q\_{k-1}, q\_{k}, q\_{k+1}, \\lambda\_{k}, \\psi\_{k}, \\eta\_{k}\\right)=0 \\\\ g\\left(q\_{k+1}, \\lambda\_{k}, \\psi\_{k}, \\eta\_{k}, s\_{k}\\right) \\geq 0 \\\\ u\_{\\min } \\leq u\_{k} \\leq u\_{\\max } \\\\ h\_{\\min } \\leq h \\leq h\_{\\max }, \\end{array} \\\] where \\(J\\) is a cost function; \\(\\alpha\\) is a positive scalar weighting parameter; \\(f\\) and \\(g\\) are the equality and inequality constraints in 31; \\(\\mathscr{Q}\\) is the set of all configuration knot points, \\(q\_{k}; \\mathscr{U}\\) is the set of all control inputs, \\(u\_{k}\\); and \\(\\mathscr{C}\\) is the set of all contact-related variables, \\(\\lambda\_{k}, \\psi\_{k}, \\eta\_{k}\\), and \\(s\_{k}\\). The penalty on the slack variables in the the cost function of 32 is a so-called "exact penalty" that has theoretical convergence guarantees with finite values of \\(\\alpha\\) \[1\]. In practice, we have observed good convergence behavior with modest values of \\(\\alpha\\). Problem (32) can be solved with standard nonlinear programming algorithms like sequential quadratic programming (SQP) and interior-point methods \[18\]. It is also straight-forward to include additional constraints on the system's state and inputs. \\section\*{6 Examples} To evaluate the proposed trajectory optimization algorithm, we demonstrate its ability to generate complex, multi-contact motions by optimizing walking trajectories for two simulated legged robots: Spring Flamingo and LittleDog. We also compare its accuracy to the first-order method used by Posa et al. \[21\] in both openand closed-loop simulations. In all cases, the optimizer was initialized with dynamically infeasible trajectories consisting of linear interpolation between initial and goal poses. No a priori information about contact forces or mode sequences was used. \\subsection\*{6.1 Spring Flamingo} Spring Flamingo is an 18 -state planar bipedal robot with actuated hips and knees and a passive spring ankle joint \[8\]. A trajectory optimization problem was defined in which the robot was required to move from an initial standing pose to a final standing pose translated to the left. The following cost function was minimized, \\\[ J=\\sum\_{i=1}^{N-1} 0.1\\left(x\_{i}-x\_{g}\\right)^{T}\\left(x\_{i}-x\_{g}\\right)+u\_{i}^{T} u\_{i}, \\\] where \\(x\_{g}\\) is the goal state. Figure 2 shows a sequence of frames taken from the optimized walking gait. The algorithm discovered an energetically efficient heel-toe gait that exploits the passive dynamics of the leg and ankle. \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-12.jpg?height=468&width=968&top\_left\_y=1516&top\_left\_x=558} \\captionsetup{labelformat=empty} \\caption{Fig. 2 Spring Flamingo optimized walking gait.} \\end{figure} \\subsection\*{6.2 LittleDog} LittleDog is a 36 -state quadrupedal robot designed by Boston Dynamics to enable research on legged locomotion \[5\]. A trajectory optimization problem was defined in which the robot was required to climb up an 11 cm step. Once again, initial and final state constraints were enforced and a simple quadratic cost function was minimized. Figure 3 shows an example climbing strategy and Figure 4 shows the corresponding sequence of modes (combinations of foot contacts) that were generated implicitly by the solver. \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-13.jpg?height=373&width=964&top\_left\_y=786&top\_left\_x=562} \\captionsetup{labelformat=empty} \\caption{Fig. 3 LittleDog climbing a step.} \\end{figure} \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-13.jpg?height=416&width=936&top\_left\_y=1368&top\_left\_x=575} \\captionsetup{labelformat=empty} \\caption{Fig. 4 Contact mode sequence for each foot from LittleDog step-climbing example.} \\end{figure} \\subsection\*{6.3 Simulation Accuracy} We compare the first-order and variational time-stepping methods in open-loop simulations of a tumbling brick hitting the ground and closed-loop simulations of the LittleDog robot tracking a walking trajectory with proportional-derivative (PD) feedback control applied to its joints. \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-14.jpg?height=450&width=808&top\_left\_y=476&top\_left\_x=638} \\captionsetup{labelformat=empty} \\caption{Fig. 5 Falling brick simulation RMS error and standard deviation} \\end{figure} Tumbling-brick simulations were initialized with twenty different randomly chosen initial conditions while varying the number of knot points. A reference solution was computed using the first-order method at a sample rate of 2 kHz. Figure 5 shows the root mean square (RMS) error (compared to the reference solution) as a function of the number of knot points. The variational method achieves better accuracy with fewer knot points than the first-order time-stepping method. To test closed-loop tracking performance, a set of walking trajectories was first optimized using both first-order and variational time-stepping dynamics as constraints. The number of knot points used to parameterize the trajectories was varied between 10 and 40. Simple PD control was applied to each joint of the robot, and simulations were performed using the first-order method at a sample rate of 2 kHz. Figure 6 shows the RMS tracking error in the robot's state. Once again, better accuracy is achieved with fewer knot points using the variational method. \\begin{figure} \\includegraphics\[width=\\textwidth\]{https://cdn.mathpix.com/cropped/57da4cd8-8f63-41e8-bfcf-4edf76cb4d07-14.jpg?height=458&width=835&top\_left\_y=1669&top\_left\_x=629} \\captionsetup{labelformat=empty} \\caption{Fig. 6 RMS tracking error for LittleDog walking with PD tracking controller.} \\end{figure} \\section\*{7 Conclusions} We have presented a new family of variational time-stepping algorithms that generalize previous methods to higher orders of integration accuracy. We derived a second-order method and incorporated it into a direct trajectory optimization algorithm that solves for contact forces along with state and input trajectories. Our numerical tests suggest that the method offers improvements over existing firstorder contact-implicit trajectory optimization algorithms, allowing smaller NLPs to be solved while maintaining reasonable accuracy. We also demonstrated the algorithm's ability to generate walking trajectories for simulated underactuated robots with minimal problem-specification effort. There are several directions for future work. First, a more extensive numerical comparison including 3rd and 4th-order time-stepping methods would allow us to better understand the trade-off between accuracy and computational cost. Second, our current MATLAB implementation requires several minutes to compute the SpringFlamingo and LittleDog plans described in the previous section. Significant speed improvements could be made with a careful C++ implementation that exploits sparsity structure of the problem. Finally, as other authors have observed \[16\], the contact mode trajectory often changes over longer timescales than the state and input trajectories. Explicitly encoding this into the NLP formulation could aid convergence and avoid unnecessary contact transitions. \\section\*{8 Acknowledgements} This work was supported by a Draper Internal Research and Development grant and a Google Faculty Research Award. The authors would like to thank Michael Posa, Inna Sharf, and the members of the Harvard Agile Robotics Lab for their helpful comments and discussions. \\section\*{References} 1. Anitescu, M.: On Using the Elastic Mode in Nonlinear Programming Approaches to Mathematical Programs with Complementarity Constraints. SIAM Journal on Optimization 15(4), 1203-1236 (2005). DOI 10.1137/S1052623402401221 2. Anitescu, M., Potra, F.A.: Formulating dynamic multi-rigid-body contact problems with friction as solvable linear complementarity problems. Nonlinear Dynamics 14(3), 231-247 (1997) 3. Betts, J.T.: Survey of Numerical Methods for Trajectory Optimization. Journal of Guidance, Control, and Dynamics 21(2), 193-207 (1998). DOI 10.2514/2.4231 4. Boyd, S., Vandenberghe, L.: Convex Optimization. Cambridge University Press (2004) 5. Buchli, J., Pratt, J., Roy, N., Murphy, M.P., Saunders, A., Moreira, C., Rizzi, A.A., Raibert, M.: The LittleDog robot. The International Journal of Robotics Research 30(2), 145-149 (2010). DOI 10.1177/0278364910387457 6. Buss, M., Hardt, M., Kiener, J., Sobotka, M., Stelzer, M., von Stryk, O., Wollherr, D.: Towards an Autonomous, Humanoid, and Dynamically Walking Robot: Modeling, Optimal Trajectory Planning, Hardware Architecture, and Experiments. In: Proceedings of the 3rd International Conference on Humanoid Robotics, pp. 2491-2496 (2003) 7. Fletcher, R., Leyffer, S.: Solving mathematical programs with complementarity constraints as nonlinear programs. Optimization Methods \\& Software 19(1), 15-40 (2004) 8. J. Pratt, G. Pratt: Intuitive control of a planar bipedal walking robot. In: Proceedings. 1998 IEEE International Conference on Robotics and Automation (Cat. No.98CH36146), vol. 3, pp. 2014-2021 vol. 3 (1998). DOI 10.1109/ROBOT.1998.680611 9. Junge, O., Marsden, J.E., Ober-Blöbaum, S.: Discrete mechanics and optimal control. IFAC Proceedings Volumes 38(1), 538-543 (2005) 10. M. Neunert, F. Farshidian, A. W. Winkler, J. Buchli: Trajectory Optimization Through Contacts and Automatic Gait Discovery for Quadrupeds. IEEE Robotics and Automation Letters 2(3), 1502-1509 (2017). DOI 10.1109/LRA.2017.2665685 11. M. Neunert, F. Farshidian, J. Buchli: Efficient whole-body trajectory optimization using contact constraint relaxation. In: 2016 IEEE-RAS 16th International Conference on Humanoid Robots (Humanoids), pp. 43-48 (15). DOI 10.1109/HUMANOIDS.2016.7803252 12. Marsden, J., Ratiu, T.: Introduction to Mechanics and Symmetry, 2 edn. Texts in Applied Mathematics. Springer, New York (1999) 13. Marsden, J.E., West, M.: Discrete Mechanics and Variational Integrators. Acta Numerica 10, 357-514 (2001) 14. Mayne, D.Q.: A second-order gradient method of optimizing non- linear discrete time systems. Int J Control 3, 8595 (1966) 15. Mombaur, K.D.: Using optimization to create self-stable human-like running. Robotica 27(3), 321-330 (2009). DOI 10.1017/s0263574708004724 16. Mordatch, I., Todorov, E., Popović, Z.: Discovery of complex behaviors through contactinvariant optimization. ACM Transactions on Graphics (TOG) 31(4), 43-43:8 (2012). DOI 10.1145/2185520.2185539 17. Moreau, J.: On unilateral constraints, friction and plasticity. In: New Variational Techniques in Mathematical Physics, pp. 172-322. Springer (1973) 18. Nocedal, J., Wright, S.J.: Numerical Optimization, 2nd edn. Springer (2006) 19. Ober-Blobaum, S., Saake, N.: Construction and analysis of higher order Galerkin variational integrators. Advances in Computational Mathematics 41, 955-986 (2015) 20. Pekarek, D., Ames, A.D., Marsden, J.E.: Discrete mechanics and optimal control applied to the compass gait biped. In: 2007 46th IEEE Conference on Decision and Control, pp. 53765382 (2007). DOI 10.1109/CDC.2007.4434296 21. Posa, M., Cantu, C., Tedrake, R.: A direct method for trajectory optimization of rigid bodies through contact. International Journal of Robotics Research 33(1), 69-81 (2014) 22. Posa, M., Kuindersma, S., Tedrake, R.: Optimization and stabilization of trajectories for constrained dynamical systems. In: Proceedings of the International Conference on Robotics and Automation (ICRA), pp. 1366-1373. IEEE, Stockholm, Sweden (2016) 23. Remy, C.D.: Optimal Exploitation of Natural Dynamics in Legged Locomotion. Ph.D. thesis, ETH ZURICH (2011) 24. Schultz, G., Mombaur, K.: Modeling and Optimal Control of Human-Like Running. IEEE/ASME Transactions on Mechatronics 15(5), 783-792 (2010) 25. Stewart, D.E., Trinkle, J.C.: An implicit time-stepping scheme for rigid body dynamics with inelastic collisions and coulomb friction. International Journal for Numerical Methods in Engineering 39(15), 2673-2691 (1996) 26. Tassa, Y., Erez, T., Todorov, E.: Synthesis and Stabilization of Complex Behaviors through Online Trajectory Optimization. In: IEEE/RSJ International Conference on Intelligent Robots and Systems (2012) 27. Todorov, E.: A convex, smooth and invertible contact model for trajectory optimization. In: Proceedings of the International Conference on Robotics and Automation (ICRA) (2011) 28. Xi, W., Remy, C.D.: Optimal Gaits and Motions for Legged Robots. In: Proceedings of the IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS) (2014) 이건 다른 논문인데.. CONTACT IMPLICIT 관련 논문이야. 그런데 \\subsection\*{6.2 LittleDog}에서 로봇이 상자 위를 올라가는데 이떄의 TRAJECTORY OPTIMIZATION(mpc는 아닌것 같다)는 어떻게 구성되는거야? CONTACT IMPLICIT이라서 너가 앞에서 말한 CONTACT PLANNER같은게 없는데... 아주 모르겠네.. 아주 자세히 (FROM SCRATCH)방식으로 설명해줘야 될것같아

---

좋다, 이 논문은 아까 우리가 얘기한  
“Contact planner + MPC” 구조가 **아예 없는**,  
**단일 큰 Trajectory Optimization (NLP)** 를 한 번에 푸는 스타일이야.

LittleDog 예제에서 실제로 어떤 OCP가 풀리는지, 논문 내용을 **처음부터 다시 짜 보면서** 설명해볼게.

---

## 0\. 큰 그림부터

LittleDog 예제는:

- **입력**:
	- LittleDog의 동역학 모델
	- 지형(바닥 + 11cm 박스)의 기하정보
	- 초기자세 $x_0$ (박스 앞에서 서 있음)
	- 최종자세 $x_f$ (박스 위에서 서 있음)
- **목표**:
	- 초기자세에서 최종자세로 가는 **관절 궤적 + 토크 + 접촉힘** 을 찾기
	- 중간에 **어떤 발이 언제 어디에 닿을지 (contact mode sequence)** 는 **따로 주지 않음**
	- 이 contact 시퀀스까지 **최적화 내부에서 자동으로 결정** → 이게 contact-implicit.
- **방법**:
	- 시간축을 $k=0,\dots,N$ knot point로 나누고
	- 각 $k$ 에 대해 configuration $q_k$ , 입력 $u_k$ , 접촉 관련 변수들을 전부 decision variable 로 둠
	- 섹션 4에서 만든 **variational time-stepping** 방정식을 **동역학 제약식** 으로 사용
	- contact는 **complementarity (또는 그 relax 버전)** 로 표현해서, “필요할 때만” 힘이 생기도록 함
	- 이 모든 걸 하나의 NLP로 만들고 SQP/Interior-Point로 품.

즉,  
우리가 앞에서 그려놓은 block-diagram의

- “Contact Planner”, “MPC” 같은 계층 구조가 없고
- 그냥 **“Direct trajectory optimization with contact-implicit dynamics”** 하나로 끝.

---

## 1\. 상태 / 입력 / 결정변수

LittleDog은 36-state 라고 했으니까 (base+관절 포함):

- 연속상태 $x = (q, v)$
	- $q \in \mathbb{R}^{n_q}$ : generalized coordinates
	- $v \in \mathbb{R}^{n_q}$ : generalized velocities

그런데 variational integrator는 $(q_k, q_{k+1})$ 두 개로 velocity를 암묵적으로 표현했지?  
그래서 **결정변수 세트** 를 이렇게 둘 수 있어:

- 모든 configuration knot:
	$$
	\mathcal{Q} = \{q_0, q_1, \dots, q_N\}
	$$
- 모든 control 입력:
	$$
	\mathcal{U} = \{u_0, \dots, u_{N-1}\}
	$$
- 각 step의 contact 관련 변수:
	$$
	\mathcal{C} = \{\lambda_k, \psi_k, \eta_k, s_k\}_{k=0}^{N-1}
	$$
	여기서
	- $\lambda_k = [\gamma_k;\, \beta_k]$ :
		- $\gamma_k$ : **normal impulse** (각 접촉점마다)
		- $\beta_k$ : **마찰(탄젠트) impulse** (pyramidal approximation)
	- $\psi_k, \eta_k$ : friction KKT에 나오는 **Lagrange multipliers**
	- $s_k$ : complementarity relax를 위한 **slack**

또한, time step $h$ 자체도 decision variable 로 두고 있어:

$$
h_{\min} \le h \le h_{\max}
$$

(논문 eq. (32) 맨 마지막 줄)

---

## 2\. 동역학 제약: Variational time-stepping

논문 4.3에서 discrete dynamics를 이렇게 썼지:

$$
D_2 \mathscr{L}_d(q_{k-1},q_k)
+ D_1 \mathscr{L}_d(q_k,q_{k+1})
+ \tfrac12 F_d(q_{k-1},q_k)
+ \tfrac12 F_d(q_k,q_{k+1})
+ J(q_{k+1})^\top \lambda_k
= 0
$$

이걸 편하게

$$
r\big(h,q_{k-1},q_k,q_{k+1}, \lambda_k\big) = 0
$$

라고 정의했고, 이게 **각 $k$ 에 대한 동역학 제약식** 이야.

여기 들어있는 것들을 정리하면:

- $\mathscr{L}_d$ :
	$$
	\mathscr{L}_d(q_k,q_{k+1})
	  = h\,\mathscr{L}\left(\tfrac{q_k+q_{k+1}}{2},
	                     \tfrac{q_{k+1}-q_k}{h}\right)
	$$
- $\mathscr{L}(q,\dot q) = T(q,\dot q) - V(q)$ :  
	로봇의 Lagrangian (kinetic − potential)
- $F_d$ :  
	외력(중력, 제어 입력) $F(q,\dot q,u)$ 를 같은 방식으로 적분해서 만든 **discrete generalized force**
- $J(q_{k+1})$ :  
	모든 contact normal + friction 방향을 generalized coordinates로 맵핑하는 Jacobian  
	(위에서 $J=\begin{bmatrix}N \\ P\end{bmatrix}$ )

**해석**  
이 식 한 줄이  
“ $k$ 번째 타임스텝 동안 제어 입력 $u_k$ , contact impulse $\lambda_k$ 를 써서  
$q_{k-1},q_k$ 에서 $q_{k+1}$ 로 갔을 때,  
Lagrange-d’Alembert + contact KKT 조건이 만족된다”는 의미야.

그러니까 모든 $k=1,\dots,N-1$ 에 대해

$$
r(h,q_{k-1},q_k,q_{k+1},\lambda_k)=0
$$

이게 trajectory optimization의 **동역학 equality constraint** 세트.

---

## 3\. Contact / friction / complementarity 제약

### 3.1 정상력 + penetration 방지

각 timestep $k$ 에 대해:

- signed distance 함수 $\phi(q)$ :  
	로봇 각 발 vs 지형(바닥, 계단 등) 사이의 **최단거리 (양수=떨어짐, 0=딱 닿음, 음수=관통)**

**접촉 조건** 은 (4.1):

$$
0 \le \gamma_k \perp \phi(q_{k+1}) \ge 0
$$

을 relax하기 전에 이렇게 가야 함.

- $\gamma_k \ge 0$ : normal force는 **밀 수만 있고 당길 수 없음**
- $\phi(q_{k+1}) \ge 0$ : 지형과 **관통 금지**
- $\gamma_k^\top \phi(q_{k+1}) = 0$ :
	- 떨어져 있으면 ( $\phi>0$ ) → 힘 0
	- 닿아 있으면 ( $\phi =0$ ) → 힘 자유롭게

### 3.2 Coulomb friction (pyramidal)

마찰은 4.2에서 KKT로 유도한 결과를 쓰면:

$$
\begin{aligned}
P \dot q_{k+1} + \psi_k e - \eta_k &= 0 \\
0 \le \psi_k \perp \big(\mu \gamma_k - e^\top \beta_k\big) &\ge 0 \\
0 \le \eta_k \perp \beta_k &\ge 0
\end{aligned}
$$

여기서

- $P$ : tangential Jacobian들을 모아놓은 행렬 ( $P=[D;-D]$ )
- $\beta_k$ : pyramidal friction cone 내부에 있는 마찰 impulse
- $\psi_k, \eta_k$ : KKT multiplier

**의미** 는:

- 발이 지면에 붙어있으면 ( $\psi_k=0$ )  
	→ 마찰이 sliding을 막도록 필요한 만큼 발생
- 발이 미끄러지면 ( $\psi_k > 0$ )  
	→ friction cone의 boundary 위에서 작용

### 3.3 Relaxed complementarity (실제 OCP에서 쓰는 형태)

직접 complementarity를 equality로 쓰면 수치적으로 너무 빡세니까, 5장에서  
**slack $s_k$** 를 도입해서 다음과 같이 inequality + penalty로 바꾼다 (eq. (31)):

각 $k$ 에 대해,

1. 동역학 + friction equality:
	$$
	r(h,q_{k-1},q_k,q_{k+1},\lambda_k) = 0
	$$
	 
	$$
	P(q_{k+1})\left(\frac{q_{k+1}-q_k}{h}\right) + \psi_k e - \eta_k = 0
	$$
2. 변수의 비음수 제약:
	$$
	\lambda_k, \psi_k, \eta_k, s_k \ge 0
	$$
3. 물리적 inequality:
	$$
	\phi(q_{k+1}) \ge 0, \qquad
	\mu\gamma_k - e^\top \beta_k \ge 0
	$$
4. complementarity relax:
	$$
	\begin{aligned}
	s_k &\ge \eta_k^\top \beta_k \\
	s_k &\ge \gamma_k^\top \phi(q_{k+1}) \\
	s_k &\ge \psi_k^\top\big(\mu\gamma_k - e^\top \beta_k\big)
	\end{aligned}
	$$

여기서 $s_k$ 를 0으로 가도록 cost에 넣으면,

- $s_k\to 0$ 이면  
	$\eta_k^\top \beta_k,\, \gamma_k^\top \phi,\, \psi_k^\top(\mu\gamma_k - e^\top\beta_k)$ 도 0으로 가야 하므로  
	→ 원래 complementarity와 거의 같아짐.

---

## 4\. Boundary 조건 & 비용함수 (Especially for LittleDog)

LittleDog 예제에서 하는 건:

> “초기 자세에서 박스 위 최종자세까지 가는 walking/climbing trajectory를 만들어라”

그래서 **경계 조건** 은 대략 이런 식:

- 초기:
	$$
	q_0 = q_{\mathrm{init}}, \quad v_0 = 0
	$$
- 최종:
	$$
	q_N = q_{\mathrm{goal}}, \quad v_N = 0
	$$
	(다리를 어떻게 올려놓을지는 goal pose에 들어가 있음.)

**비용** 은 논문에 “simple quadratic cost”라고만 되어 있지만,  
형태는 Spring Flamingo 예제랑 비슷하게:

$$
J(h,\mathcal{Q},\mathcal{U})
  = \sum_{k=1}^{N-1}
     \Big(
       (x_k-x_g)^\top Q (x_k-x_g)
       + u_k^\top R u_k
     \Big),
$$

이런 류야. (실제로는 state tracking weight 0.1, input weight 1.0 같은 식.)

그리고 slack에 대한 penalty 추가 (eq. (32)):

$$
J_{\text{total}} =
J(h,\mathcal{Q},\mathcal{U})
+ \alpha \sum_{k=1}^{N-1} s_k
$$

$\alpha>0$ 를 적당히 크게 두면

- 수치적으로는 좀 부드럽게 contact를 허용하면서
- 최적해에서는 $s_k$ 가 작아지도록 유도.

---

## 5\. 최종 NLP (LittleDog step-climb OCP)

이제 이걸 한 번에 **OCP/NLP** 로 쓰면:

$$
\begin{aligned}
\min_{h,\mathcal{Q},\mathcal{U},\mathcal{C}} \quad
& J(h,\mathcal{Q},\mathcal{U})
+ \alpha \sum_{k=1}^{N-1} s_k \\
\text{s.t.}\quad
& r(h,q_{k-1},q_k,q_{k+1},\lambda_k) = 0, \quad k=1,\dots,N-1, \\
& P(q_{k+1})\left(\frac{q_{k+1}-q_k}{h}\right)
   + \psi_k e - \eta_k = 0, \\
& \phi(q_{k+1}) \ge 0,\quad
  \mu\gamma_k - e^\top \beta_k \ge 0, \\
& s_k - \eta_k^\top\beta_k \ge 0, \\
& s_k - \gamma_k^\top\phi(q_{k+1}) \ge 0, \\
& s_k - \psi_k^\top(\mu\gamma_k - e^\top\beta_k) \ge 0, \\
& \lambda_k,\psi_k,\eta_k,s_k \ge 0, \\
& u_{\min} \le u_k \le u_{\max},\\
& h_{\min} \le h \le h_{\max},\\
& q_0 = q_{\mathrm{init}},\; q_N = q_{\mathrm{goal}}.
\end{aligned}
$$

이게 바로 LittleDog step-climb 예제에서 실제로 푸는 **contact-implicit trajectory optimization 문제** 라고 보면 된다.

여기서 중요한 건:

- **어떤 발이 언제 박스/바닥과 접촉할지 따로 미리 안 정함.**
	- 각 발에 대해, 모든 시간 step마다 $\phi(q_{k+1})$ 가 올라가고 내려가고 하면서,
	- complementarity (또는 relax) 와 비용의 trade-off 안에서
	- “이 시간대에 이 foot이 여기 있는 게 좋겠다”가 **자동으로 정해짐**
	- 그래프 4 (mode sequence figure)가 바로 그렇게 **solver가 발견한 contact mode 시퀀스** 를 그려놓은 것.
- 그러니까, 우리가 앞에서 설명한 block diagram의  
	**“Contact Planner”** 역할을 하는 놈이 **따로 블럭으로 존재하는 게 아니라**,
	- 이 큰 NLP 자체의 일부 제약(φ, γ, β, ψ, η, s, complementarity)인 셈이야.

---

## 6\. “MPC가 아니다” 라는 점

마지막으로, 네가 물은 것처럼 이건 **MPC가 아니라 OCP** 야:

- 이 논문 예제에서는
	- **한 번** trajectory optimization(NLP)을 풀어서
	- 완전한 open-loop reference (q(t),u(t),contact schedule)를 얻고,
	- 그걸 PD controller가 추종하는 closed-loop simulation을 해 본 것.
- MPC라면:
	- 위와 비슷한 문제를 **매 control step마다** 다시 풀고,
	- 첫 control $u_0^\*$ 만 쓰고, horizon을 앞으로 밀어가겠지.
	- 이 논문은 거기까진 안 갔고, “high-accuracy contact-implicit traj opt” 에 집중.

---

요약하면:

> LittleDog가 박스 위로 올라가는 예제는  
> 상태 $q_k$ , 입력 $u_k$ , contact impulse $\lambda_k$ 등을 모두 decision variable로 두고,  
> variational time-stepping dynamics + relaxed complementarity 제약을 걸어  
> 초기자세→박스 위 최종자세로 가는 궤적을 찾는 **단일 NLP OCP** 다.  
> 별도의 contact planner가 없는 대신, contact 시퀀스가 **최적화 내부의 complementarity 제약을 통해 자동으로 생성** 된다.

혹시

- “내가 쓰고 있는 (DDP / AL-IPDDP) 포맷으로 이 contact-implicit OCP를 옮기고 싶다”거나
- “simple 1D 예제로 complementarity가 contact mode를 어떻게 선택하는지 보고 싶다”

같은 게 있으면, 그 버전으로도 다시 풀어서 적어줄게.

---

오케이.. 조금 다른 프레임워크구나. 잘 기억해둬 나중에 쓰일수도 있어., 하지만 이제 1. 가운데: Kinodynamic Contact Planner + Whole-Body Control로 돌아가자. 여기서 MPC는 Kinodynamic Contact Planner로 쓰인다고 했는데 그럼 여기서 나온 아웃풋이랑 Whole-Body Control이랑 무슨 관계고 Whole-Body Control은 어떻게 작동하는거야

---

좋아, 이제 **가운데 그림(킨다이내믹 컨택 플래너 + WBC)** 구조를 좀 더 제대로 “수식 레벨”로 정리해보자.

---

## 1\. 역할 분담부터 다시 정리

- **Kinodynamic Contact Planner (MPC)**
	- 상태: CoM 위치/속도, 모멘텀 등 **단순화된(centroidal) 상태**
	- 결정변수:
		- CoM 궤적 $c_k,\dot c_k,h_k$
		- 각 발의 접촉 위치 $p_{i,k}$
		- 접촉 힘 $f_{i,k}$ , 접촉/비접촉 모드 $\sigma_{i,k}$
	- 산출물(출력):
		- 앞으로 $N$ 스텝 동안의 **CoM / base reference 궤적**
		- 각 발의 **contact schedule** (언제 stance/swing인지)
		- 각 발의 **touchdown 위치 / contact patch**
- **Whole-Body Control (WBC)**
	- 입력:
		1. 센서에서 읽은 실제 전신 상태 $(q(t),\dot q(t))$
		2. 위에서 말한 **레퍼런스 궤적** (CoM, 발 위치, 모드 등)
	- 출력:
		- **이번 control tick에서 모터에 줄 토크 $\tau(t)$**
	- 방식:
		- full rigid-body dynamics + contact constraint를 만족시키면서  
			CoM/발/자세가 kinodynamic 계획을 따라가도록 하는 **고속 QP / 최적제어 1-step 문제**

---

## 2\. Kinodynamic Planner → 어떤 reference를 내보내나?

앞에서 우리가 대략 이렇게 썼지:

$$
x_k^c =
\begin{bmatrix}
c_k \\ \dot c_k \\ h_k
\end{bmatrix},\qquad
u_k = \{f_{i,k},p_{i,k},\sigma_{i,k}\}_{i\in\mathcal F}
$$

OCP는 예를 들어

$$
\begin{aligned}
\min_{\{x_k^c,u_k\}} \quad
& \sum_{k=0}^{N_c-1}
\Big(
\|c_k - c_k^{\mathrm{ref}}\|_{Q_c}^2
+ \|\dot c_k - \dot c_k^{\mathrm{ref}}\|_{Q_v}^2
+ \|h_k\|_{Q_h}^2
+ \sum_i \|f_{i,k}\|_{R_f}^2
\Big) \\
& + \|c_{N_c}-c_{N_c}^{\mathrm{ref}}\|_{Q_f}^2 \\
\text{s.t.}\quad
& x_{k+1}^c = f_c(x_k^c, f_k,p_k), \\
& \text{마찰원뿔, 단측, contact patch 제약 등}
\end{aligned}
$$

이걸 MPC 식으로 돌리면, 현재 시간 $t$ 에서:

- Horizon $N_c$ 동안의
	$$
	\{c_k^\*, \dot c_k^\*, h_k^\*, p_{i,k}^\*, \sigma_{i,k}^\*\}_{k=0}^{N_c}
	$$
	를 얻고,
- 여기서 **가까운 미래 구간** 만 꺼내서,  
	continuous reference로 보간해서
	$$
	c^{\text{ref}}(t),\ \dot c^{\text{ref}}(t),\ h^{\text{ref}}(t),
	$$

\\quad  
p\_{i}^{\\text{ref}}(t),\\ \\sigma\_i^{\\text{ref}}(t)  
\]  
을 만든 다음

→ 이걸 **WBC의 타겟** 으로 넘겨준다.

즉, Kinodynamic Planner가 하는 일 =  
**“앞으로 CoM이 이렇게 움직이고, 이 시간엔 이 발이 여기 닿아있고, 저 발은 스윙한다”** 라는 고수준 계획을 뱉어내는 것.

---

## 3\. Whole-Body Control: 수식으로 보면 뭐 하는 놈인가?

이제 WBC는 full robot dynamics를 쓴다.  
전형적인 rigid-body 식:

$$
M(q)\ddot q + h(q,\dot q) = S^\top \tau + J_c(q)^\top f
$$
- $M(q)$ : 관성행렬
- $h(q,\dot q)$ : 코리올리+중력+기타
- $S$ : actuated joint 선택 행렬
- $J_c(q)$ : 현재 stance 발들에 대한 contact Jacobian
- $f$ : stance 발 contact force (일반화 힘 공간)

### 3.1 WBC의 결정변수

한 control step에서 WBC가 풀어야 하는 QP의 결정변수는 보통:

- 전신 가속도 $\ddot q$
- stance contact force $f$
- joint torques $\tau$

(혹은 $\ddot q, f$ 만 변수로 두고 $\tau$ 는 dynamics에서 풀어내기도 함.)

### 3.2 task formulation (목표)

Kinodynamic planner가 준 레퍼런스를 tracking해야 하니까, 몇 가지 **task** 를 만든다:

1. **CoM tracking task**
	- 실제 CoM:
		$$
		x_{\text{com}}(q) \in\mathbb R^3,\quad
		\dot x_{\text{com}} = J_{\text{com}}(q)\dot q
		$$
	- 원하는 가속도 (PD + feedforward):
		$$
		\ddot x_{\text{com}}^{\text{des}} =
		  \ddot c^{\text{ref}}
		  + K_p (c^{\text{ref}} - x_{\text{com}})
		  + K_d (\dot c^{\text{ref}} - \dot x_{\text{com}})
		$$
	- kinematics 관계:
		$$
		\ddot x_{\text{com}} = J_{\text{com}}\ddot q + \dot J_{\text{com}}\dot q
		$$
	- → 에러:
		$$
		e_{\text{com}} =
		  J_{\text{com}}\ddot q + \dot J_{\text{com}}\dot q
		    - \ddot x_{\text{com}}^{\text{des}}
		$$
2. **stance foot task**  
	planner가 준 contact 위치 $p_i^{\text{ref}}$ 를 유지:
	- foot 위치 $x_i(q)$ , Jacobian $J_i(q)$
	- 원하는 발 가속도:
		$$
		\ddot x_i^{\text{des}} =
		  K_p (p_i^{\text{ref}} - x_i)
		  - K_d \dot x_i
		$$
		(완전히 붙어있게 하고 싶으면 position hold)
	- 관계:
		$$
		\ddot x_i = J_i \ddot q + \dot J_i \dot q
		$$
	- 에러:
		$$
		e_i =
		  J_i\ddot q + \dot J_i\dot q
		  - \ddot x_i^{\text{des}}
		$$
3. **swing foot task**  
	swing foot에 대해서는 planner가 미리 준 **스윙 궤적** $x_i^{\text{sw,ref}}(t)$ 를 따라가기.
4. **posture / joint regularization task**
	- 예: “허리는 직립을 유지하고 싶다”, “팔은 기본자세 근처에 있어라” 등:
		$$
		e_{\text{posture}} = \ddot q - \ddot q_{\text{posture}}^{\text{des}}
		$$

이런 task들을 모두 **quadratic cost** 에 넣으면:

$$
\begin{aligned}
\min_{\ddot q,\tau,f}\quad
& \|e_{\text{com}}\|_{Q_{\text{com}}}^2
+ \sum_{i\in\mathcal S} \|e_i\|_{Q_{\text{stance}}}^2
+ \sum_{j\in\mathcal{SW}} \|e_j\|_{Q_{\text{swing}}}^2
+ \|\tau\|_{R_\tau}^2
+ \|\ddot q\|_{R_q}^2
\end{aligned}
$$

여기서 $\mathcal S$ = stance feet, $\mathcal{SW}$ = swing feet  
(어떤 발이 stance/swing 인지는 **planner가 준 $\sigma_i^{\text{ref}}(t)$** 로 결정.)

### 3.3 WBC의 제약식

이 cost를 최소화하면서, 다음 제약을 만족시켜야 한다:

1. **rigid-body dynamics**
	$$
	M(q)\ddot q + h(q,\dot q)
	= S^\top \tau + J_c(q)^\top f
	$$
2. **stance 발 contact kinematics (non-slip)**  
	→ 위에서 stance foot task를 **제약** 으로 넣을 수도 있고,  
	보통은 “수직방향 0속도/0가속도” 를 equality,  
	접선방향은 cost로 두기도 함.
3. **마찰 원뿔 / 단측**:
	$$
	f_i^\top n \ge 0,\qquad
	\|f_i^{\text{tan}}\| \le \mu_i f_i^\top n
	$$
4. **토크 제한**:
	$$
	\tau_{\min} \le \tau \le \tau_{\max}
	$$

이렇게 해서 한 control tick마다 QP:

$$
\begin{aligned}
\min_{\ddot q,\tau,f}\quad
& \text{(위의 task cost)} \\
\text{s.t.}\quad
& \text{동역학 + contact + 한계 제약}
\end{aligned}
$$

을 풀고, 나온 $\tau^\*$ 를 **모터로 보내는 것** 이 바로 Whole-Body Control.

---

## 4\. Kinodynamic Planner & WBC 사이의 관계를 한 줄로

정리하면:

- **Kinodynamic Contact Planner (MPC)**
	- “앞으로 1~2초 동안 CoM이 이렇게 움직이고,  
		이 발은 언제 어디에 닿고, 이 시간에는 stance/swing이다”  
		→ 이런 **high-level contact & CoM 계획** 을 생성.
- **Whole-Body Control (WBC)**
	- 지금 로봇의 실제 상태와 이 레퍼런스를 보고
	- full rigid-body + contact dynamics QP를 풀어서  
		**그 계획을 실제 joint torque로 구현**.

즉,

> Planner = **미래 계획을 세우는 “브레인”**  
> WBC = 그 계획을 **물리적으로 만족시키도록 몸을 움직이는 “근육/척수 reflex QP”**

라고 생각하면 된다.

---

원하면 이걸 너의 multi-phase OCP notation (예: Phase 1: kino planner, Phase 2: WBC QP) 에 맞춰서 한 번에 쓰는 버전도 LaTeX로 다시 정리해줄게.

---

흠 아래 논문봐바.. %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %2345678901234567890123456789012345678901234567890123456789012345678901234567890 % 1 2 3 4 5 6 7 8 %\\documentclass\[letterpaper, 10 pt, conference\]{ieeeconf} % Comment this line out if you need a4paper \\documentclass\[letterpaper, 10pt, conference\]{ieeeconf} % Use this line for a4 paper \\IEEEoverridecommandlockouts % This command is only needed if % you want to use the \\thanks command \\overrideIEEEmargins % Needed to meet printer requirements. %In case you encounter the following error: %Error 1010 The PDF file may be corrupt (unable to open PDF file) OR %Error 1000 An error occurred while parsing a contents stream. Unable to analyze the PDF file. %This is a known problem with pdfLaTeX conversion filter. The file cannot be opened with acrobat reader %Please use one of the alternatives below to circumvent this error by uncommenting one or the other %\\pdfobjcompresslevel=0 %\\pdfminorversion=4 % See the \\addtolength command later in the file to balance the column lengths % on the last page of the document % The following packages can be found on http:\\\\www.ctan.org %\\usepackage{graphics} % for pdf, bitmapped graphics files %\\usepackage{epsfig} % for postscript graphics files %\\usepackage{mathptmx} % assumes new font selection scheme installed %\\usepackage{times} % assumes new font selection scheme installed \\usepackage{amsmath} % assumes amsmath package installed \\usepackage{amssymb} % assumes amsmath package installed \\usepackage{soul} \\newcommand{\\gtur}\[1\]{\\textcolor{red}{#1}} \\newcommand{\\vmod}\[1\]{\\textcolor{blue}{#1}} \\def\\MujocoAdaptive{ \\centering{ \\includegraphics\[width=0.24\\textwidth\]{images/adaptation\_mujoco/1.png} \\includegraphics\[width=0.24\\textwidth\]{images/adaptation\_mujoco/2.png} \\includegraphics\[width=0.24\\textwidth\]{images/adaptation\_mujoco/3.png} \\includegraphics\[width=0.24\\textwidth\]{images/adaptation\_mujoco/4.png} } %\\centering{ %\\includegraphics\[width=0.30\\textwidth\]{images/adaptation\_mujoco/sampling\_1.png} %\\includegraphics\[width=0.30\\textwidth\]{images/adaptation\_mujoco/sampling\_2.png} %\\includegraphics\[width=0.30\\textwidth\]{images/adaptation\_mujoco/sampling\_3.png} %} } %\\usepackage{xcolor} %\\definecolor{lgray}{gray}{0.30} %\\usepackage{eso-pic} %\\AddToShipoutPictureBG\*{% % \\AtPageUpperLeft{% % \\makebox\[\\pdfpagewidth\]{\\raisebox{\\dimexpr-\\height-20pt}{% % \\textcolor{lgray} { % Accepted for publication at the 2024 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS) } % }}% % }% %} \\usepackage{xcolor} \\usepackage{eso-pic} \\AddToShipoutPictureBG\*{% \\AtPageUpperLeft{% \\setlength{\\unitlength}{1mm}% \\put(-9.5,-9){\\makebox(\\paperwidth,0)\[c\]{\\parbox{0.9\\textwidth}{2024 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), pp. 13757-13764}}} } } \\AddToShipoutPictureBG\*{% \\AtPageUpperLeft{% \\setlength{\\unitlength}{1mm}% \\put(-9.5,-14){\\makebox(\\paperwidth,0)\[c\]{\\parbox{0.9\\textwidth}{DOI: \\href{https://ieeexplore.ieee.org/document/10801698}{10.1109/IROS58592.2024.10801698}}}} } } %\\title{ \\vspace{-45pt} \\normalsize Accepted for publication at the 2024 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS) \\\\ \\vspace{30pt} %\\LARGE \\bf On the Benefits of GPU Sample-Based Stochastic \\\\ Predictive Controllers for Legged Locomotion} \\title{\\LARGE \\bf On the Benefits of GPU Sample-Based Stochastic \\\\ Predictive Controllers for Legged Locomotion } \\author{Giulio Turrisi$^{1}$, Valerio Modugno$^{2}$, Lorenzo Amatucci$^{1}$, Dimitrios Kanoulas$^{2}$, Claudio Semini$^{1}$% <-this % stops a space \\thanks{$^{1}$ These authors are with the Dynamic Legged Systems Laboratory, Istituto Italiano di Tecnologia (IIT), Genova, Italy. E-mail: {\\tt\\small name.lastname@iit.it}}% \\thanks{$^{2}$ These authors are with the Department of Computer Science, University College London, Gower Street, WC1E 6BT, London, UK. E-mail: {\\tt\\small \\{v.modugno, d.kanoulas\\}@ucl.ac.uk}}% \\thanks{This work was partially supported by the UKRI Future Leaders Fellowship \[MR/V025333/1\] (RoboHike)}% <-this % stops a space } \\input{boldfacemath.tex} \\usepackage{duckuments} \\usepackage{graphicx} \\usepackage{amsmath} \\usepackage{algpseudocode} \\usepackage{algorithm} \\usepackage{xcolor} \\usepackage{booktabs} \\usepackage{hyperref} % Define a new command for colored text % #1: color, #2: text \\newcommand{\\coloredtext}\[2\]{\\textcolor{#1}{#2}} \\begin{document} \\maketitle \\thispagestyle{empty} \\pagestyle{empty} %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\begin{abstract} Quadrupedal robots excel in mobility, navigating complex terrains with agility. However, their complex control systems present challenges that are still far from being fully addressed. In this paper, we introduce the use of Sample-Based Stochastic control strategies for quadrupedal robots, as an alternative to traditional optimal control laws. We show that Sample-Based Stochastic methods, supported by GPU acceleration, can be effectively applied to real quadruped robots. In particular, in this work, we focus on achieving gait frequency adaptation, a notable challenge in quadrupedal locomotion for gradient-based methods. To validate the effectiveness of Sample-Based Stochastic controllers we test two distinct approaches for quadrupedal robots and compare them against a conventional gradient-based Model Predictive Control system. Our findings, validated both in simulation and on a real 21Kg Aliengo quadruped, demonstrate that our method is on par with a traditional Model Predictive Control strategy when the robot is subject to zero or moderate disturbance, while it surpasses gradient-based methods in handling sustained external disturbances, thanks to the straightforward gait adaptation strategy that is possible to achieve within their formulation. %Accompanying video at \\url{https://youtu.be/0KcTnGYjJPw}. Code at \\url{https://github.com/iit-DLSLab/Quadruped-PyMPC}. \\end{abstract} %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\section{INTRODUCTION} The superior mobility of quadrupedal robots allows them to navigate through uneven landscapes, climb obstacles, and maintain stability on slippery surfaces, showcasing a level of adaptability that closely mirrors the capabilities of their biological counterparts \\cite{Biswal2017}. However, the advantages offered by quadrupedal robots come at the price of increased complexity in designing and implementing effective locomotion controllers. In recent years, the field of robotics has seen a significant surge in the development of innovative control solutions for legged robots, particularly quadrupedal systems \\cite{lunardi2024}. This advancement is fueled by the aim to realize sophisticated locomotion strategies that are capable of seamlessly adapting to diverse and challenging real-world scenarios. %in real-time. The quest for advanced quadrupedal mobility has pushed researchers to explore a variety of control methodologies, from analytical optimization and Model Predictive Control (MPC) \\cite{dicarlo2018} and purely end-to-end Reinforcement Learning strategy \\cite{Rudin2022} to cutting-edge machine learning strategies that blend reinforcement learning with traditional optimization techniques \\cite{omar2023}. \\begin{figure}\[!t\] \\vspace{15pt} \\centering{ \\includegraphics\[width=0.48\\textwidth\]{images/cool\_pic.pdf} } \\caption{The illustration depicts the application of a Sample-Based Stochastic (SBS) predictive controller for gait generation in a quadrupedal robot. Each gait sequence, sampled from a distribution, corresponds to a unique set of control actions at various gait frequencies. These sequences are evaluated based on their predicted cost over the forecast horizon. The most promising sequences—referred to as the elite samples—are then used to update the sampling distribution, optimizing the controller's future action selections. } \\label{fig:robot\_real} \\vspace{-10pt} %\\vspace{-18pt} \\end{figure} Sample-Based Stochastic (SBS) methodologies are rapidly gaining traction \\cite{howell2022} and represent a valid alternative to control mobile robots. This strategy diverges from traditional control methods by relying on a distribution-based generation and evaluation of a multitude of potential solutions sampled from the search space, rather than exclusively depending on gradient-based optimization techniques. % section Historically, SBS optimization methods \\cite{Stulp2012} have emerged as a compelling alternative to analytical approaches in instances where gradients are intractable or nonexistent. These methods have proven particularly useful in robotic applications where the complexity of the robot's interactions with its environment precludes the straightforward application of gradient-based techniques. SBS methods can uncover effective strategies for controlling robots in diverse and challenging situations by sampling a wide range of possible solutions and evaluating their performance. % section We believe that adopting SBS control strategies in quadrupedal robotics could represent a significant advancement, offering a flexible and robust framework for developing locomotion and maneuvering capabilities that can adapt in real-time to the ever-changing demands of real-world environments. Moreover, the widespread adoption of programming languages and libraries like JAX \\cite{Bradbury2018} opens up unprecedented opportunities for implementing real-time SBS control solutions in real robotics platforms. JAX is a high-performance library designed for numerical computing, particularly well-suited for the demands of parallel large-scale computation. In this study, we show the application of GPU-accelerated, SBS real-time controllers for quadruped robots, demonstrating that SBS methods can match the performance of traditional gradient-based controls while reducing controller complexity. Furthermore, we highlight the SBS controller's adaptability by easily addressing challenges like gait frequency adaptation, a persistent issue in quadrupedal locomotion research \\cite{amatucci}. To summarize, our contributions are: \\begin{itemize} \\item The first implementation of a GPU-accelerated Sample-Based Stochastic (SBS) control strategy for the direct control of a 12 degrees of freedom quadrupedal robot, fully integrated within a comprehensive locomotion control framework. \\item Introduction of a straightforward gait adaptation strategy, illustrating the SBS's ability to optimize robot locomotion under external disturbances. \\item A detailed comparative analysis of two SBS control strategies against established gradient-based optimal controllers, underscoring the practical advantages and effectiveness of the SBS approach in real-world scenarios. % \\item Evaluation and comparison of two SBS control strategies to identify the most effective solution. \\item An open-source code repository\\footnote{code repository: https://github.com/iit-DLSLab/Quadruped-PyMPC}, for the rapid implementation and testing of SBS control strategies for quadrupedal robots. \\end{itemize} %\\subsection{Outline} The paper is organized as follows: Section~\\ref{sec:rel\_works} reviews related works, providing a foundation and context for our research. Section~\\ref{sec:SBS} delves into SBS control methods and their application to the predictive case. In Section~\\ref{sec:method}, we explore how SBS predictive control methods can be effectively applied for quadrupedal-legged locomotion. Section~\\ref{sec:results} presents the experimental results, showcasing SBS controllers on a real Unitree Aliengo\\footnote{aliengo quadruped robot: https://www.unitree.com/products/aliengo}. Finally, Section~\\ref{sec:conclusion} concludes the paper, summarizing our findings and suggesting directions for future research. \\section{RELATED WORKS}\\label{sec:rel\_works} The challenge of achieving effective quadrupedal locomotion has traditionally been addressed through analytical gradient-based methods. For instance, in the approach outlined by \\cite{dicarlo2018}, the authors develop an optimal control strategy based on linearized rigid body dynamics. This strategy demonstrates the potential for practical application in real quadrupedal robots. In \\cite{kang2022} the authors employ a Nonlinear Model Predictive Control (NMPC) to track retargeted animal motions, while in \\cite{Ruben2023} the authors propose an NMPC approach to traverse rough terrain using elevation maps input to optimize footstep locations. It is important to note that all these analytical methods often depend on complex structures that require the presence of external solvers, such as qpOASES~\\cite{qpOASES}, or HPIPM~\\cite{HPIPM}, and gradient information. Even though all these methods display great robustness derived from the inherent stability of the optimal control framework, this strength is somewhat offset by their lack of adaptability, stemming from the necessity for continuous and differentiable costs within their formulations. Another promising avenue for addressing locomotion challenges has been Reinforcement Learning (RL) strategies, which have yielded impressive outcomes in various applications thanks to their ability to handle sparse rewards or costs that are not differentiable. In \\cite{cheng2023} and \\cite{zhuang2023} the authors propose different RL policies for performing parkour-like motions with real robotic quadrupeds. In \\cite{Rudin2022} the authors introduce an end-to-end RL policy for quadrupeds navigation. Despite the great results achieved by RL approaches, a significant limitation is their lack of generalizability to different tasks without undergoing comprehensive retraining. This constraint means that for each new problem, the RL model often requires a fresh training cycle, which can be resource-intensive. Furthermore, the black-box nature of these methods often presents challenges related to the safe deployment of the policies in the real world. SBS methods emerge as a powerful hybrid, merging the precision of model-based analytical optimal control techniques with the inherent adaptability of RL approaches. These methods have shown remarkable potential in generating complex behaviors through a limited number of concurrent samples. For instance, in \\cite{howell2022, asmar2022}, the efficacy of SBS methods in creating sophisticated behaviors is demonstrated only within simulated environments. Several studies have validated the effectiveness of SBS methods on actual robotic platforms \\cite{Pravitra2021, Williams2017}, highlighting their practical applicability. In \\cite{Yang2019}, the authors attempted to integrate a sample-based controller with RL, but due to the platform's simplicity and its limited degrees of freedom, the application fell short of a comprehensive locomotion scenario. Despite a wide array of methods being successfully applied across various robotic systems, there remains a noticeable gap in their application to locomotion. Finally in \\cite{hutter\_sampling}, the authors introduce an SBS strategy with an auxiliary policy for real-time operation due to CPU limitations on sample size. Conversely, our GPU-accelerated SBS controller allows for direct, real-time robot control without such limitations. \\section{SAMPLE-BASED STOCHASTIC OPTIMIZATION}\\label{sec:SBS} SBS methods, which have been utilized extensively in the last decade in robotics applications \\cite{Modugno2017, Stulp2012}, often employ the multivariate Gaussian distribution as the cornerstone for exploring the parameters landscape. This distribution, denoted as $\\mathcal{N}(\\boldsymbol{\\theta}, \\Cm)$, where $\\boldsymbol{\\theta}$ represents the mean and $\\Cm$ the covariance matrix, provides a probabilistic framework for generating parameter samples. Within this context, it is possible to identify a general structure for SBS optimization as shown in Algorithm~\\ref{alg:SO}. \\begin{algorithm} \\caption{Generic iteration of Sample-Based Stochastic optimizer}\\label{alg:SO} \\label{alg:generic\_iteration\_SBS} \\begin{algorithmic}\[1\] \\State $\\thetav\_{k=1 \\ldots K} \\sim \\mathcal{N}(\\thetav, \\Cm)$ \\Comment{\\textbf{Sampling}} \\State $J\_k = \\text{CostEval}(\\thetav\_k)$ \\Comment{\\textbf{Evaluation}} \\State $\\thetav\_{k=1 \\ldots K}, \\leftarrow \\text{sort}(\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K})$ \\Comment{\\textbf{Sorting}} \\State $J\_{k=1 \\ldots K} \\leftarrow \\text{extract sorted costs}$ \\State \\textbf{Update}: \\begin{itemize} \\item $\\thetav^{\\text{new}} = \\text{UpdateMean}(\\thetav\_{k=1 \\ldots K\_e},J\_{k=1 \\ldots K\_e})$ \\item $\\Cm^{\\text{new}} = \\text{UpdateCov}(\\thetav\_{k=1 \\ldots K\_e}, J\_{k=1 \\ldots K\_e})$ \\end{itemize} \\end{algorithmic} \\end{algorithm} The process starts with the \\textbf{sampling} phase, where $K$ samples $\\boldsymbol{\\theta}\_{k=1 \\ldots K}$ are drawn from the multivariate Gaussian distribution. Following the sample generation, an \\textbf{evaluation} and \\textbf{ordering} steps are performed, where each parameter set $\\boldsymbol{\\theta}\_k$ is evaluated using the cost function $J\\left(\\boldsymbol{\\theta}\_k\\right)$. The samples are then ranked in ascending order of their cost values, prioritizing those that indicate lower costs. Finally, in the \\textbf{update} phase, the algorithm refines the parameters of the Gaussian distribution, concentrating on the 'elite' samples. This subset consists of the top $K\_e$ samples from the sorted list, representing the most promising directions for further exploration. The mean and covariance are updated to guide the subsequent sampling toward more promising regions of the parameter space. To converge to the optimal solution of the cost function, it is necessary to execute these four phases multiple times iteratively. \\subsection{Sample-Based Stochastic Methods for Predictive Control} The essence of applying SBS methods lies in performing a complete rollout over a certain horizon to compute the cost function to optimize w.r.t. to the decision variables. Therefore in the context of predictive SBS with a horizon of $N$ steps, the $\\text{CostEval}(\\cdot)$ function defined for computing $J\_k$ associated with the kth sample becomes: \\begin{algorithm} \\caption{Rollout($\\thetav\_k$)}\\label{alg:rollout} \\begin{algorithmic}\[1\] \\For{$i = 0$ to $N-1$} \\State $\\uv\_i = \\piv(\\thetav\_k, \\xv\_i,t\_i)$ \\State $\\xv\_{i+1} = \\fv\_i(\\xv\_i,\\uv\_i)$ \\State $J\_k = J\_k + r(\\uv\_i,\\xv\_i,\\xv^{r}\_i)$ \\EndFor \\State $\\text{return} \\, J\_k$ \\end{algorithmic} \\end{algorithm} where $\\piv(\\thetav\_k, \\xv\_i, t\_i)$ represents a control policy that depends on the sample decision variables $\\thetav\_k$, $\\fv\_i(\\xv\_i,\\uv\_i)$ represents the discretized dynamics of the system to be controlled, $r(\\uv\_i,\\xv\_i,\\xv^{r}\_i)$ represents the one-step cost associated with the current state-input pair, and $\\xv^{r}\_i$ defines the desired state reference. Using sampling-based methods in the context of MPC is simple in practice because it does not require the use of any optimizers, like HPIPM or qpOASES. Classical optimizers often come with a host of practical challenges such as scalability issues, handling discontinuities, and dependency on gradient information. On the other hand, SBS methods, being gradient-free, offer the flexibility to compute solutions across a wide range of scenarios, including those with discontinuities, which are particularly prevalent in multi-contact systems. Even though SBS methods are traditionally viewed as sample-inefficient, %when compared to gradient-based methods, advancements in software solutions like JAX now enable the parallel evaluation of a large number of rollouts. this issue is greatly mitigated by leveraging the computational power of modern GPUs. %, the issue of sample inefficiency is greatly mitigated. This parallelization does not only enhance efficiency, but also allows for the randomization of other features of the control problem. Such capabilities significantly expand the practical applicability of SBS methods in MPC, as we will illustrate in the subsequent section in the context of legged locomotion. In a predictive control scenario, for the sake of efficiency, we conduct just a single iteration of Algorithm~\\ref{alg:generic\_iteration\_SBS} at every time step. To enhance the search process for successive iterations, we employ a strategy known as \\textit{warm-starting}. This entails initiating each new search from the solution obtained in the previous iteration. This significantly accelerates the optimization cycle, ensuring that our methods remain computationally viable even in scenarios demanding real-time decision-making. In this work, we employed two SBS predictive methods: the Na\\"{i}ve SBS optimizer and the Model Predictive Path integral (MPPI) optimizer \\cite{Theodorou2010}. \\subsection{Na\\"{i}ve SBS Optimizer} We introduced the Na\\"{i}ve SBS method as a baseline to demonstrate the effectiveness of SBS methods, even when the algorithm's structure is markedly simple. In this approach, we employ a straightforward UpdateMean($\\cdot$) strategy where, at each iteration, the chosen elite sample is always the best-performing one. To maintain the algorithm's simplicity, we do not update the covariance from one iteration to the next, leaving it unchanged. This decision to keep the covariance constant is crucial for sustaining robust exploration capabilities, which we find to be highly beneficial in this context. A generic iteration of the Na\\"{i}ve SBS Optimizer is summarized in Algorithm~\\ref{alg:SO\_naive}, where with $\\thetav^{\*}$ we define the best sample drawn during one iteration. \\begin{algorithm} \\caption{One iteration of the Na\\"{i}ve Optimizer}\\label{alg:SO\_naive} \\begin{algorithmic}\[1\] \\State $\\thetav\_{k=1 \\ldots K} \\sim \\mathcal{N}(\\thetav, \\Cm)$ \\State $J\_k = \\text{Rollout}(\\thetav\_k)$ \\State $\\thetav\_{k=1 \\ldots K} \\leftarrow \\text{sort}(\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K})$ \\State \\textbf{Update}: \\begin{itemize} \\item $\\thetav^{\\text{new}} = \\thetav^{\*}$ \\Comment{Current best as new mean} \\item $\\Cm^{\\text{new}} = \\Cm$ \\Comment{Covariance is unchanged} \\end{itemize} \\end{algorithmic} \\end{algorithm} \\subsection{Model Predictive Path Integral Optimizer} The MPPI algorithm originates from fundamental optimal control principles and derives its name from utilizing the Feynman-Kac lemma. This approach reformulates the Hamilton-Jacobi-Bellman (HJB) equations into evaluating an expectation over all possible trajectories (or paths) that the system could take, weighted by their performance of path integral that can be effectively estimated using Monte Carlo methods as shown in \\cite{Theodorou2010}. This weighting scheme reflects the principle that trajectories leading to lower costs are more likely to be close to the optimal path. The rollout weighting procedure is defined as \\begin{align\*} &\\tilde{\\omega}\_i = \\exp\\left(-\\frac{1}{\\lambda} \\cdot (J\_{i} - \\beta)\\right) (\\omega\_i \\cdot \\thetav\_{i}) \\end{align\*} \\begin{align\*} &\\Omega = \\sum\_{i=1}^{K} \\tilde{\\omega}\_i &\\thetav^{\\text{new}} = \\sum\_{i=1}^{K}(\\omega\_i \\cdot \\thetav\_{i}) \\end{align\*} where $\\beta = J\_1, \\quad \\lambda = 1 $ represent respectively a normalization factor and the temperature parameter of MPPI, $ \\tilde{\\omega\_i}$ and $\\omega\_i=\\frac{\\tilde{\\omega}\_i}{\\Omega}$ represent the weight and the normalized weight associated with each sample $\\thetav\_i$. A full representation of the MPPI algorithm is shown in Algorithm~\\ref{alg:SO\_MPPI}. \\begin{algorithm} \\caption{One iteration of the MPPI Optimzer}\\label{alg:SO\_MPPI} \\begin{algorithmic}\[1\] \\State $\\thetav\_{k=1 \\ldots K} \\sim \\mathcal{N}(\\thetav, \\Cm)$ \\Comment{Sampling} \\State $J\_k = \\text{Rollout}(\\thetav\_k)$ \\Comment{Evaluation} \\State $\\thetav\_{k=1 \\ldots K} \\leftarrow \\text{sort}(\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K})$ \\Comment{Sorting} \\State $J\_{k=1 \\ldots K} \\leftarrow \\text{extract sorted costs}$ \\State \\textbf{Update:} \\begin{itemize} \\item $\\text{UpdateMean}(\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K})$ \\item $\\Cm^{\\text{new}} = \\Cm $ \\Comment{Covariance is unchanged} \\end{itemize} \\item\[\] \\Function{$\\text{UpdateMean}$}{$\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K}$} \\State $\\beta = J\_1$ \\Comment{Best cost after sorting} \\State $\\lambda = 1$ \\State Initialize $\\tilde{\\omega}\_i$ for each sample \\For{$i = 1$ to $K$} \\State $\\tilde{\\omega}\_i = \\exp\\left(-\\frac{1}{\\lambda} \\cdot (J\_{k\_i} - \\beta)\\right)$ \\EndFor \\State $\\Omega = \\sum\_{i=1}^K \\tilde{\\omega}\_i$ \\For{$i = 1$ to $K$} \\State $\\omega\_i = \\frac{\\tilde{\\omega}\_i}{\\Omega}$ \\Comment{Normalize weights} \\EndFor \\State $\\omega\_{k=1\\ldots,K} \\leftarrow \[\\omega\_1,\\ldots,\\omega\_K\]$ \\State $\\thetav^{\\text{new}} = \\sum\_{i=1}^K(\\omega\_{k=1\\ldots,K} \\cdot \\thetav\_{k=1 \\ldots K})$ \\EndFunction \\end{algorithmic} \\end{algorithm} \\section{LEGGED LOCOMOTION WITH SBS PREDICTIVE CONTROLLER}\\label{sec:method} In this section, we demonstrate the applicability of the SBS predictive control framework to the problem of legged locomotion. Specifically, we showcase the versatility of SBS methods in extending beyond basic locomotion control to optimize additional aspects of robot walking, such as gait frequency, which is known to be complex to optimize within a gradient-based approach in real-time~\\cite{winkler}. Our proposed control architecture operates by sampling $K$ sets of decision variables, denoted as $\\thetav = \[\\thetav\_1, \\thetav\_2\]$, at each time step. Here, $\\thetav\_1$ controls the method $\\text{computeContactSequence}(\\thetav\_1)$ which generates different gaits $\\deltav$, whereas $\\thetav\_2$ determines the behavior of the mapping policy $\\Gammam=\\sigmav(\\thetav\_2)$ that provides the input contact forces $\\Gammam$. To evaluate each parameter set $\\thetav\_k$, we calculate the associated costs performing parallel rollout on the GPU. For this, we employ a discretized model $\\fv(\\xv,\\uv,\\deltav)$ based upon the Single Rigid Body Dynamics (SRBD) to advance the system dynamics over $N$ steps and a single step cost $r(\\uv\_i,\\xv\_i,\\xv\_i^{r})$, which represent the tracking cost between the reference state $\\xv\_i^{r}$ and the current system state $\\xv\_i$. Following this evaluation, we update the mean of the Gaussian distribution $\\mathcal{N}(\\thetav, \\Cm)$, which is then passed to a low-level control block that computes the robot's torques. In parallel, we compute the foothold reference where the robot needs to step in, which is then passed to the next MPC control loop, and the swing trajectory for the legs that are not currently in contact with the ground. This separation of tasks is generally adopted for controllers that utilize the SRBD model. More details are provided in Section~\\ref{subsec:model}. A depiction of the methodology is presented in the blocks scheme in Figure~\\ref{fig:block\_scheme}, where with \\textit{Leg Control Framework} we refer to the foothold and swing references, and the low-level control computation routines described above. Finally, a detailed description of the SBS predictive controller adapted for legged locomotion is provided in Algorithm~\\ref{alg:Pipeline}. %In the next Sections, we will provide a brief description of the SRBD model employed, the control policy, and the \\begin{figure\*}\[!t\] \\vspace{-5pt}%ADL \\centering{ \\includegraphics\[width=0.93\\textwidth\]{images/control\_scheme.pdf} } \\caption{Block scheme of the proposed control method. From left to right: first, we command the robot with a user-defined reference, which is then passed to the SBS controller that performs a parallel evaluation of the best control actions in GPU; concurrently, a leg control framework generates foothold references, swing trajectories, and low-level control actions, considering the MPC solution.} \\label{fig:block\_scheme} \\vspace{-10pt}%ADL \\end{figure\*} \\begin{algorithm}\[h!\] \\caption{SBS Predictive Controller for Locomotion} \\begin{algorithmic} \\State $\\textbf{Given:}$ \\State $\\xv\_{0} \\, \\text{current state estimation}$ \\State $\\thetav\_{k=1 \\ldots K} \\sim \\mathcal{N}(\\thetav, \\Cm)$ \\For{$\\textbf{each sample } k \\text{ (parallel GPU execution)}$} \\State $J\_k = \\text{Rollout}(\\thetav\_k,\\xv\_{0})$ \\Comment{See Algorithm~\\ref{alg:rollout} } \\EndFor \\State $\\thetav\_{k=1 \\ldots K} \\leftarrow \\text{sort}(\\thetav\_{k=1 \\ldots K}, J\_{k=1 \\ldots K})$ \\item $\[\\thetav^{\\text{new}}\_1,\\thetav^{\\text{new}}\_2\] = \\text{UpdateMean}(\\thetav\_{k=1 \\ldots K\_e},J\_{k=1 \\ldots K\_e})$ \\item $\\Cm^{\\text{new}} = \\Cm$ \\item\[\] \\Function{$\\piv$}{$\\thetav, t\_j$} \\State $\[\\thetav\_1,\\thetav\_2\] \\gets \\thetav$ \\State $\\deltav\_j \\gets \\text{computeContactSequence}(\\thetav\_1)$ \\State $\\Gammam\_j \\gets \\sigmav((t^\\text{knot}\_{1,\\ldots,P}, \\thetav\_{2,k}), t\_j)$ \\State $\\uv\_j=\[\\Gammam\_j,\\deltav\_j\]$ \\EndFunction \\end{algorithmic} \\label{alg:Pipeline} \\end{algorithm} \\subsection{Model Formulation}\\label{subsec:model} This section outlines the model-based approach for a quadrupedal robot used in the $\\text{Rollout}(\\cdot)$ function, adopting a simplified Single Rigid Body Dynamics (SRBD) model from \\cite{Rathod2021}. This model focuses on the quadruped's core translational and rotational movements, omitting the swinging legs' dynamics. This is a suitable approximation since the bulk of a quadruped's mass is typically in its trunk. The robot's dynamics are described using two reference frames: an inertial frame $\\mathcal{W}$, and a body-aligned frame $\\mathcal{C}$ at the Center of Mass (CoM), simplifying the inertia tensor representation. The SRBD model is articulated through a state representation in the CoM frame \\begin{equation} \\hspace{-5pt} \\resizebox{\\columnwidth}{!}{$\\left\[\\begin{array}{c}\\dot{\\pv}\_{\\mathrm{c}} \\\\ \\dot{\\vv}\_{\\mathrm{c}} \\\\ \\dot{\\Phi} \\\\ \\dot{\\mathcal{\\omegav}}\\end{array}\\right\]=\\left\[\\begin{array}{c}\\vv\_{\\mathrm{c}} \\\\ 1 / m \\sum\_{i=1}^4 \\delta\_i \\Gammam\_i+\\gv \\\\ \\Em^{\\prime-1}(\\Phim)\_{\\mathcal{C}} \\omegav \\\\ -{ }\_{\\mathcal{C}} \\IIm\_{\\mathrm{c}}^{-1}\\left({ }\_c \\omegav \\times{ }\_{\\mathcal{C}} \\IIm\_{\\mathrm{c}}\\right)\_{\\mathcal{C}} \\omegav+\\sum\_{i=1}^4 \\delta\_{i \\mathcal{C}} \\IIm\_{\\mathrm{c}}^{-1}{ }\_{\\mathcal{C}} \\pv\_{\\mathrm{cf}, i} \\times{ }\_{\\mathcal{C}} \\Gammam\_i\\end{array}\\right\]$} \\label{eq:srbd\_model} \\end{equation} with $m$ characterizing the robot mass subjected to gravitational acceleration $\\gv$. Moreover, $\\vv\_c \\in \\mathbb{R}^3$ and $\\dot{\\vv}\_c \\in \\mathbb{R}^3$, respectively, depict the CoM velocity and acceleration. The interaction between the robot and the environment is mediated by the Ground Reaction Forces (GRFs) $\\Gammam\_i \\in \\mathbb{R}^3$ at each foot $i$, while the robot's orientation and motion dynamics are captured by the inertia tensor ${}\_{\\mathcal{C}}\\IIm\_c \\in \\mathbb{R}^{3 \\times 3}$ at the CoM and the base's angular acceleration ${}\_{\\mathcal{C}}\\dot{\\omegav} \\in \\mathbb{R}^3$. The positional relationship between the CoM $\\pv\_c \\in \\mathbb{R}^3$ and each foot $i$'s position $\\pv\_{f,i} \\in \\mathbb{R}^3$ is denoted as $\\pv\_{cf,i} \\in \\mathbb{R}^3$. $\\Phi = (\\phi, \\theta, \\psi)$ represents the robot body orientation where $\\phi, \\theta, \\psi,$ are the roll, pitch, and yaw respectively, while $\\Em^{\\prime-1}$ is a mapping from the SRBD angles to Euler rates (see \\cite{Rathod2021}). To model the capacity of each foot $i$ to exert contact forces, binary parameters $\\delta\_i = \\{0, 1\\}$ are employed, indicating the presence or absence of ground contact where the index $i$ indicates one of the four legs. The system's state and control are represented by vectors $\\xv = (\\pv\_c, \\vv\_c, \\Phi, {}\_{\\mathcal{C}}\\omegav)$ and $\\Gammam= (\\Gammam\_1, \\ldots, \\Gammam\_4)$. The input to the system model can be defined as $\\uv=\[\\Gammam,\\deltav\]$, making it possible to formulate the discrete dynamics of the robot as: \\\[ \\xv\_{j+1} = \\fv\_i(\\xv\_j, \\uv\_j), \\\] where $\\boldsymbol{\\delta}\_j$ encapsulates the contact state of all four legs at the $j$th timestep, which normally, in model-based controllers, are pre-computed to attain a tractable optimization problem (see Section~\\ref{subsec:gait\_opt}). In the following, we show how we parametrize the GRFs and the contact parameters $\\deltav\_j$ to solve the aforementioned control problem efficiently. \\subsection{GRFs Parametrization}\\label{subsec:grf} In this study, we implement a simple parametrization to represent the actual control actions $\\Gammam\_i$ for input into the SRBD model over the prediction horizon $N$. The introduction of this intermediate representation serves a dual purpose: firstly, it enables the projection of the control variable across the prediction horizon into a more manageable, lower-dimensional space; secondly, it inherently ensures the smoothness of the control actions. As in \\cite{howell2022}, our approach utilizes cubic splines for this task. Specifically, within each sample $\\thetav\_k$, the decision variable $\\thetav\_{2,k} \\in \\mathbb{R}^{P}$ represents a time-indexed sequence of $P$ knots, each allocated to specific time instants $t^{\\text{knot}}\_{1,\\ldots,P}$. For any given input time $t$, the spline's evaluation is then determined as \\begin{equation} \\Gammam = \\sigmav((t^\\text{knot}\_{1,\\ldots,P}, \\thetav\_{2,k}), t) \\end{equation} and its output value is then constrained to respect friction cone constraints to guarantee non-slipping conditions. \\subsection{Gait Optimization}\\label{subsec:gait\_opt} Gradient-based methods for legged locomotion often precompute the contact status of each leg as a fixed vector $\\deltav$ due to the challenges posed by Linear Complementary Constraints, which complicate analytical gradient computations~\\cite{NMPC\_contact}. To address this, fixed periodic gaits like trotting or pacing are commonly used for their simplicity and effectiveness, despite the trade-off between robustness and energy efficiency~\\cite{different\_gait}. While some studies have attempted to optimize gait periodicity using heuristics, these optimizations typically occur outside the control loop~\\cite{amatucci}, \\cite{Boussema}. SBS controllers, however, are not limited by the constraints of gradient-based methods, allowing for the direct optimization of gait parameters within the MPC framework. A periodic gait is characterized by the step frequency $f\_s$ and the duty factor $D\_f$, defining the stance and swing times for each leg as $T\_{st} = \\frac{D\_f}{f\_s}$ and $T\_{sw} = \\frac{1 - D\_f}{f\_s}$, respectively. This work optimizes step frequency $f\_s$ by discretizing it over a fixed range and parametrizing it with $\\thetav\_1$. The function $\\text{computeContactSequence}(\\thetav\_1)$ calculates lift-off events and $\\deltav$ for the MPC horizon. To promote energy efficiency, we introduce a regularization term in $J$ for $\\thetav\_1$ towards a nominal stepping frequency. %\\subsection{Outer Level Control} \\subsection{Leg Control Framework} The outer control loop, operating concurrently with the MPC, consists of three modules: a \\textit{foothold reference generator}, a \\textit{swing reference generator}, and a \\textit{low-level} torque command module. The foothold reference generator calculates the stepping points for each leg using: \\begin{equation} \\pv\_{f,i} = \\pv\_{hip,i} + \\frac{T\_{st}}{2}\\vv\_c^d + \\sqrt{\\frac{\\pv\_{c,z}}{g}}(\\vv\_c - \\vv\_c^d), \\label{eq:foothold} \\end{equation} where $\\pv\_{hip,i}$ represents the hip position, $\\vv\_c^d$ the desired velocity, and $\\pv\_{c,z}$ the height of the CoM. The last term in (\\ref{eq:foothold}) adjusts footholds for handling external disturbances. Swing trajectories for legs in the air are generated by the swing reference generator using cubic splines, linking lift-off points to the touchdown points $\\pv\_f$ with a nominal stepping height. The low-level module translates Ground Reaction Forces from Algorithm~\\ref{alg:Pipeline} into motor torques for stance legs as $ \\tauv\_{st} = -\\Jm^\\top(\\qv)\\Gammam$, and for swing legs using inertia, Jacobian matrices, and PD control for foot trajectory adherence. These components ensure dynamic, disturbance-compensated locomotion with precise control over foot placement and swing motion. \\section{RESULTS}\\label{sec:results} We validated our proposed controllers through simulations and real-world experiments on the 21kg Unitree Aliengo robot. We compared three controllers: \\begin{enumerate} \\item acados \\cite{Verschueren2019}: an optimization-based approach using the same model from Section~\\ref{sec:method}-A, \\item Na\\"{i}ve Optimizer: described in Section~\\ref{sec:SBS}-B, \\item MPPI: detailed in Section~\\ref{sec:SBS}-C. \\end{enumerate} Their performance was evaluated under various disturbances in Mujoco simulations~\\cite{todorov2012mujoco} and actual hardware tests. All methods were tested with a horizon length of \\(N = 12\\), a discretization time of 0.02 seconds, and a trotting gait using a nominal stepping frequency of \\(f\_s^{n}= 1.3\\)Hz. Acados ran on an Intel 13700H CPU, while the SBS controllers utilized an Nvidia 4050 mobile GPU that can draw a maximum of $30$W of power, making it ideally suitable for being carried directly on board a quadruped robot. We used a quadratic cost function for defining the control task \\begin{equation\*} J = (\\xv - \\xv^r)^\\top \\Qm (\\xv - \\xv^r) + (\\uv - \\uv^r)^\\top \\Rm (\\uv - \\uv^r), \\end{equation\*} where \\(\\Qm\\), \\(\\Rm\\), are positive diagonal weighting matrices. For gait optimization, we regularized the stepping frequency towards a nominal, more energy-efficient value, using \\begin{equation\*} J = J + \\rho (\\thetav\_1 - \\thetav^r\_1)^2, \\end{equation\*} with \\(\\rho\\) as a scalar weight and \\(\\thetav^r\_1 = f\_s^{n}\\). The variable \\(\\thetav\_1\\) ranged between \\(\[f\_s^{n}, 2.4\]\\)Hz, and sampled using a uniform distribution. We choose to discretize for simplicity $\\thetav\_1$ with three different values, such as $f\_s^{n}$, $2.0$, $2.4$, with $f\_s^{n}$ defining a nominal more energy-efficient gait while $2.4$ a more robust one, but a more fine-grained discretization step can be employed at need. \\begin{figure}\[!t\] \\vspace{-15pt} \\centering{ \\includegraphics\[width=0.48\\textwidth\]{images/time\_comparison.pdf} } \\vspace{-15pt} \\centering{ \\includegraphics\[width=0.48\\textwidth\]{images/performance\_comparison.pdf} } \\vspace{-15pt} \\caption{Comparison between acados, na\\"{i}ve optimizer, and mppi, commanding to the robot a forward linear velocity of 0.5 m/s. Top: box plot of the computation time (SBS methods perform 10000 rollouts at each time step); bottom: box plot of the tracking error. The box extends from the first to the third quartile of the data, with the orange line and the green triangle that depict the median and the mean values, respectively. } \\vspace{-5pt} \\label{fig:computational\_time} \\end{figure} \\subsection{Simulation Results without Gait Adaptation} We evaluated the computational efficiency and tracking accuracy of each control method, with SBS methods optimizing over 10,000 rollouts. We aim to demonstrate the practicality of SBS methods, benefiting from simple implementation without dependency on QP solvers, as detailed in Section~\\ref{sec:SBS}-A. Simulations involved random external disturbances (wrenches within +/- 5N/Nm) applied to the robot CoM with a duration of $2$ seconds every $2$ seconds. Figure~\\ref{fig:computational\_time} shows competitive computational times for all methods and slightly quicker execution for SBS approaches, advantageous for minimizing control delays. In our case, MPPI is faster than (2) since in the last we sample from multiple Gaussian distributions. Tracking performance under a forward velocity command of 0.5m/s was comparable across methods, with acados (1) marginally outperforming the Na\\"{i}ve approach (2) and MPPI (3) as shown in Figure~\\ref{fig:computational\_time} thanks to the more fine-grained control action obtained by exploiting the gradient information. During our tests, we have observed that with a large sample size, differences between methods (2) and (3) are less noticeable, but become significant with fewer rollouts. Hence, in the following, we compare acados and Na\\"{i}ve sampling for brevity. \\subsection{Simulation Results with Gait Adaptation} \\begin{figure}\[!t\] \\vspace{-15pt} \\centering{ \\includegraphics\[width=0.46\\textwidth\]{images/adaptive\_step\_freq\_comparison.pdf} } %\\vspace{-5pt} \\includegraphics\[width=0.46\\textwidth\]{images/adaptive\_step\_frequency\_simulation\_value.pdf} \\vspace{-7pt} \\caption{Comparison between acados and na\\"{i}ve optimizer with gait adaptation, under a strong lateral disturbance (40N) applied for $3$ seconds. Top: the CoM evolution under the two control laws, with the dotted line that represents the position range (for the SBS method) in which the external disturbance is applied to the robot; bottom: the step-frequency adaptation profile achieved with the na\\"{i}ve optimizer.} \\label{fig:performance\_gait\_adaptation} \\vspace{-10pt} \\end{figure} The straightforward simplicity of sampling-based methods and their capability of optimizing over zero-gradient information, as explained in Section~\\ref{sec:method}-C, make sampling-based controllers an appealing method for legged locomotion. To validate this claim, in Figure~\\ref{fig:performance\_gait\_adaptation}, we compare the CoM trajectory of Aliengo using acados and na\\"{i}ve sampling with gait adaptation using a strong later push of 40N applied at the CoM of the robot. In this simulation, we furthermore commanded a lateral velocity of 0.1 m/s to the system. As can be seen in Figure~\\ref{fig:performance\_gait\_adaptation} (bottom), na\\"{i}ve sampling can optimize the stepping frequency at need, increasing the overall robustness of the controller and avoiding the loss of stability of the robot which occurs with the gradient-based controller. In fact, after the application of the disturbance at around second 2, the stepping frequency is automatically increased, and after the disturbance vanishes (around second 4.2), the frequency is slowly restored to the nominal value $f\_s^{n}$. We confirmed this result statistically by analyzing the success rate of methods (1), (2) with and without gait adaptation over 50 different episode simulations, where we applied to the robot CoM random wrench disturbances in the range of +/- 20 \[N,Nm\]. In Table~\\ref{tab:analysis}, we report the obtained results, showing that the gait adaptation strategy embedded inside the SBS controller greatly increases the system's capability to prevent accidental falls and mean tracking errors. The reader can refer to the accompanying video\\footnote{video: https://youtu.be/E4iz9fZsfxA} to visualize the simulated results. \\begin{table}\[h!\] \\caption{Statistical Analysis over 50 different episodes} \\begin{center} \\begin{tabular}{@{} l l l l l @{}} \\toprule\[0.4mm\] \\textbf{Description} & \\textbf{Mean Cost} & \\textbf{Success Rate \\%} \\\\ \\midrule acados & \\hspace{4mm}0.12& \\hspace{7mm}32 \\\\ na\\"{i}ve sampling& \\hspace{4mm}0.14& \\hspace{7mm}37\\\\ na\\"{i}ve sampling w/ gait adaptation& \\hspace{4mm}\\textbf{0.08}& \\hspace{7mm}\\textbf{80} \\\\ \\bottomrule\[0.4mm\] \\end{tabular} \\label{tab:analysis} \\end{center} \\vspace{-5pt} \\end{table} \\begin{figure\*}\[!t\] %\\vspace{5pt} \\MujocoAdaptive \\includegraphics\[width=1.\\textwidth\]{images/adaptive\_step\_frequency\_experiment\_value.pdf} \\caption{Top: snapshots of the robot response during trotting, controlled by the na\\"{i}ve sampling technique, to an external disturbance. Bottom: step-frequency adaptation profile during the same experiment.} \\label{fig:acados\_vs\_sampling\_shot} \\vspace{-15pt} \\end{figure\*} \\subsection{Experiment Results on Real Quadruped} The na\\"{i}ve sampling controller was validated on the real robot on two different gaits, such as trotting and pacing (see the accompanying video). Furthermore, we replicated the simulation results shown in Figure~\\ref{fig:performance\_gait\_adaptation}, perturbing both acados and the sampling controller with strong lateral pushes. As can be seen in Figure~\\ref{fig:acados\_vs\_sampling\_shot}, we obtain a similar behavior to the one achieved in simulation, with the sampling-based controller able to modulate the step frequency at need. In the accompanying video, we report on the same experiment performed using method (1). %\\begin{figure}\[!h\] %\\vspace{-5pt} %\\centering{ %\\includegraphics\[width=0.48\\textwidth\]{images/velocity\_vs\_freq.pdf} %} %\\vspace{-15pt} %\\caption{just changing the desired velocity, the system changes the step frequency. We could do this test on the real robot} %\\label{fig:vel\_vs\_step\_freq} %\\end{figure} \\section{CONCLUSION}\\label{sec:conclusion} In conclusion, this paper demonstrated the efficacy of SBS control strategies for quadrupedal robots, offering a robust alternative to conventional gradient-based controls. Our study highlights the SBS methods' success in real-world applications, particularly in achieving real-time gait frequency adaptation—a significant hurdle for gradient-based approaches. Comparative testing against traditional MPC approaches underline the SBS controllers' comparable performance under minimal or moderate disturbances, and superior handling of severe disturbances due to their flexible formulation that allows the optimization of other controller aspects like the gait frequency. Future work will focus on applying SBS controllers with the full dynamics of quadrupedal systems for direct torque control and integrating visual feedback to enhance their operational capabilities in complex environments. %\\addtolength{\\textheight}{-12cm} % This command serves to balance the column lengths % on the last page of the document manually. It shortens % the textheight of the last page by a suitable amount. % This command does not take effect until the next page % so it should come on the page before the last. Make % sure that you do not shorten the textheight too much. %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\bibliographystyle{IEEEtran} \\bibliography{biblio} \\end{document} 이 논문도 1번 inodynamic Contact Planner+WBC인것같은데.. 너가 말한거랑 조금 다른데.. 여기서 각 발의 접촉 위치 𝑝 𝑖, 𝑘 p i,k 같은건 제어입력이 아니야..

---

맞아, 이 논문도 **가운데 박스(“Kino-dynamic Model MPC + Whole-Body Control”) 계열** 이라고 봐도 되는데,  
내가 아까 일반적으로 설명했던 “ $p_{i,k}$ 까지 다 최적화하는 kinodynamic contact planner”보다 **조금 더 단순한 버전** 이야.

핵심 차이만 먼저 말하면:

> 이 논문에서 **MPC(=SBS predictive controller)** 의 “제어변수”는  
> **(1) 접촉 시퀀스를 정하는 파라미터 $\theta_1$ (step frequency) +  
> (2) GRF(발 가반력) 궤적을 정하는 파라미터 $\theta_2$**  
> 이고,  
> **발 위치 $p_{f,i}$ 는 아예 OCP 결정변수가 아니라, 바깥 “Leg Control Framework”에서 히유리스틱으로 계산하는 값** 이야.

그래서 구조는 비슷하지만, 역할 분배가 다르다고 보면 된다.

---

## 1\. 이 논문에서의 “Kinodynamic MPC” 수식 정리

이 논문에서 predictive controller는 **SRBD(Single Rigid Body Dynamics)** 를 쓰는 간소화된 모델-MPC야.

상태:

$$
x =
\begin{bmatrix}
p_c \\ v_c \\ \Phi \\ \omega
\end{bmatrix}
$$
- $p_c$ : CoM 위치
- $v_c$ : CoM 속도
- $\Phi = (\phi,\theta,\psi)$ : 롤-피치-요
- $\omega$ : 몸체 각속도

입력(실제로는 $\theta$ 로 parameterized):

$$
u_j = \begin{bmatrix}
\Gamma_j \\ \delta_j
\end{bmatrix}
$$
- $\Gamma_j = (\Gamma_{1,j},\dots,\Gamma_{4,j})$ : 각 발의 GRF
- $\delta_j = (\delta_{1,j},\dots,\delta_{4,j})$ : 발 $i$ 가 그 시점에 **stance인지(swing인지)** 표시하는 0/1 contact flag

SRBD dynamics (논문 eq.(\\ref{eq:srbd\_model})의 이산형):

$$
x_{j+1} = f(x_j, \Gamma_j, \delta_j)
$$

---

### 1.1 그런데 제어변수는 uju\_j가 아니라 θ\\theta

SBS 최적화에서 직접 튜닝하는 건 **각 시점의 $u_j$** 가 아니라,  
그걸 생성해주는 “파라미터” $\theta = [\theta_1,\theta_2]$ 야.

- $\theta_1$ : **gait / step frequency** 관련 파라미터
	- 함수 $\delta_j = \text{computeContactSequence}(\theta_1)$ 로 **contact 시퀀스** 를 생성  
		→ trotting, pacing, plus step frequency 변경.
- $\theta_2$ : **GRF spline 파라미터**
	- cubic spline $\Gamma_j = \sigma(\theta_2, t_j)$ 로 예측구간 전체의 GRF 궤적 생성.

그래서 한 rollout은:

$$
\begin{aligned}
x_0 &= \text{현재 상태 추정} \\
\text{for } j=0..N-1: \quad
& \delta_j = \text{computeContactSequence}(\theta_1) \\
& \Gamma_j = \sigma(\theta_2, t_j) \\
& u_j = [\Gamma_j,\delta_j] \\
& x_{j+1} = f(x_j,u_j) \\
& J(\theta) \mathrel{+}= r(x_j,u_j,x_j^{\text{ref}}) 
\end{aligned}
$$

여기서 목적함수는 (논문에서):

$$
J(\theta) = \sum_{j=0}^{N-1} 
\big[
(x_j - x_j^{\text{ref}})^\top Q (x_j - x_j^{\text{ref}})
+ (u_j-u_j^{\text{ref}})^\top R (u_j-u_j^{\text{ref}})
\big]
+ \rho(\theta_1 - \theta_1^r)^2
$$
- 마지막 항 $(\theta_1 - \theta_1^r)^2$ 가 **nominal step-frequency에서 너무 멀어지지 않게** 하는 regularization.

**결론**: 이 논문의 OCP에서 **최적화하는 건 $\theta_1,\theta_2$** 이고,  
각 시점의 입력 $u_j = [\Gamma_j,\delta_j]$ 는 $\theta$ 로부터 생성되는 함수값이다.

여기에는 **발 위치 $p_{f,i,j}$** 가 전혀 안 들어감.  
이게 너가 말한 “ $p_{i,k}$ 같은 건 제어입력이 아니다”의 정확한 의미야.

---

## 2\. 그럼 발 위치 pf,ip\_{f,i} 는 어디서 나오나?

발 위치는 **별도의 “Leg Control Framework”** 에서 계산해:

논문 식 (\\ref{eq:foothold}):

$$
p_{f,i} = p_{\text{hip},i}
+ \frac{T_{\text{st}}}{2} v_c^d
+ \sqrt{\frac{p_{c,z}}{g}}\,(v_c - v_c^d)
$$
- $p_{\text{hip},i}$ : 현재 힙 위치
- $v_c^d$ : 원하는 CoM 속도
- $p_{c,z}$ : CoM 높이
- 마지막 항이 **disturbance 있을 때 foothold를 앞으로 더 뻗어서 안정화** 하는 보정.

즉

- **$p_{f,i}$ 는 “kinodynamic MPC 결정변수”가 아니라,  
	현재 CoM 상태 & 원하는 속도 & gait timing을 이용한 히유리스틱 함수 출력.**
- 이 $p_{f,i}$ 를 기반으로 swing foot spline, low-level torque를 만든다.

그래서 구조상:

- SBS-MPC: SRBD 모델 기반으로 **CoM + GRF + contact timing (gait freq)** 를 최적화
- Leg control framework:
	- 위 결과 + 사용자가 원하는 velocity → **foothold 위치 $p_{f,i}$** 생성
	- swing trajectory 생성 (cubic spline)
	- stance leg에 대해서는 $\tau_{\text{st}} = -J(q)^\top \Gamma$
	- swing leg은 발 trajectory tracking PD + 역기구학

이게 바로 **내가 말한 WBC(whole-body control)** 역할을 담당하는 부분이야.  
(이 논문은 full QP-WBC 까지는 아니고, 약간 더 단순한 inverse dynamics/PD 구조지만, 개념은 같다.)

---

## 3\. 그래서 “중앙 Kinodynamic planner + WBC” 그림과의 정확한 대응

내가 일반 케이스로 설명했던 건 “조금 더 리치한” kinodynamic planner:

- 결정변수:  
	$\{c_k,\dot c_k,h_k,p_{i,k},f_{i,k},\sigma_{i,k}\}$
- 즉, **발 위치 $p_{i,k}$** 도 OCP 안에서 함께 최적화하는 형태  
	(예: 일부 NMPC footstep optimization 논문들).

반면 이 SBS 논문은:

- 결정변수:
	$$
	\theta_1 = \text{gait / step frequency},\quad
	\theta_2 = \text{GRF spline parameter}
	$$
- contact 상태 $\delta_j(\theta_1)$ : MPC 내부에서 결정
- 발 위치 $p_{f,i}$ : **OCP 밖에서** 히유리스틱으로 계산.

그래서:

1. **Kinodynamic contact planner (중앙 초록 박스)**
	- 여기서는 “SRBD-based SBS predictive controller”
	- CoM/상태 $x_j$ , GRF $\Gamma_j$ , contact schedule $\delta_j$ 를 고른다.
	- long horizon, 낮은 update rate.
2. **Whole-Body Control (아래 초록 박스)**
	- `Leg Control Framework`
		- gait timing & CoM 상태를 받아 foothold $p_{f,i}$ 생성
		- swing foot trajectory & low-level torques 계산
	- full robot kinematics/dynamics 사용, high rate.

---

## 4\. 요약해서 말하면

- 네 말대로, 이 논문은 **“Kinodynamic planner + Leg-level WBC” 구조** 에 속한다.
- **차이점** 은:
	- 내가 일반적으로 설명한 경우:  
		$\{p_{i,k}\}$ 까지 OCP 결정변수.
	- 이 논문:  
		OCP는 **gait frequency + GRF** 만 최적화하고,  
		발 위치 $p_{f,i}$ 는 아래 레벨에서 **히유리스틱** 으로 계산.

즉, “같은 계열 아키텍처인데, contact 위치까지 최적화하는 풀버전이 아니라,  
SRBD-MPC는 힘/주기만 고르고, 발 위치는 WBC 모듈이 알아서 잡아주는 버전”이라고 정리하면 돼.

원하면, 이 논문 기준으로

- (1) “Kinodynamic MPC OCP 수식”
- (2) “발 위치/leg control을 포함한 전체 계층적 OCP/OCF 그림”  
	을 네 논문 스타일 LaTeX으로 정리해서 만들어 줄게.

---

그럼 이 논문에서 \\tau\_{\\mathrm{st}}=-J(q)^{\\top} \\Gamma 이건 뭐하는거야?? srbd mpc에서 나온 결과인 grf와 gait timiing이 legged control framework ( Leg control framework: 위 결과 + 사용자가 원하는 velocity → foothold 위치 𝑝 𝑓, 𝑖 p f,i 생성 swing trajectory 생성 (cubic spline) stance leg에 대해서는 𝜏 st = − 𝐽 ( 𝑞 ) ⊤ Γ τ st =−J(q) ⊤ Γ swing leg은 발 trajectory tracking PD + 역기구학)??

---

맞아, 딱 **그 연결 고리** 가 맞아.  
이 논문에서

$$
\tau_{\mathrm{st}} = -J(q)^{\top}\Gamma
$$

는 \*\*“SRBD MPC가 계산한 GRF를 실제 관절 토크로 바꿔주는 단계”\*\*야.  
\= Kinodynamic planner → Leg control framework → 모터 토크 연결.

천천히 쪼개보자.

---

## 1\. 기호 다시 정리

- $\Gamma = (\Gamma_1,\dots,\Gamma_4)$ :  
	SRBD MPC가 예측구간에서 최적화한 **각 발의 Ground Reaction Force(GRF)**  
	(논문의 $\Gammam_i$ )
- $J(q)$ : stance 다리의 Jacobian
	- 각 stance 발 $i$ 에 대해 $J_i(q) \in \mathbb R^{3\times n_i}$
	- joint 속도 $\dot q$ → 발 선속도 $\dot x_i$ 를 맵핑
	$$
	\dot x_i = J_i(q)\dot q
	$$
- $\tau_{\mathrm{st}}$ : stance 다리의 **관절 토크 벡터**

---

## 2\. 왜 τ=J⊤f\\tau = J^\\top f (혹은 −J⊤f-J^\\top f) 가 나오냐?

원리는 아주 간단한 **가상일(virtual work)** 원리야.

1. 발에 작용하는 힘 $f$ (여기선 $\Gamma_i$ )가 있을 때
2. 관절이 아주 작은 변위 $\delta q$ 만큼 움직이면,
3. 발의 변위는 $\delta x_i = J_i(q)\,\delta q$

그럼 외력이 하는 가상일:

$$
\delta W
= f^\top \delta x_i
= f^\top (J_i \delta q)
= (J_i^\top f)^\top \delta q
$$

반대로, **관절 토크 $\tau$** 가 같은 운동을 만들 때 하는 가상일:

$$
\delta W = \tau^\top \delta q
$$

두 가상일이 같다고 놓으면

$$
\tau = J_i^\top f
$$

이게 우리가 늘 보는 “Jacobian transpose” 관절 토크 공식이야.

이 논문 식에서 **마이너스가 붙은 이유** 는,  
$\Gamma_i$ 를 “ **지면이 몸에 가하는 힘** ”으로 정의했느냐,  
“몸이 지면에 가하는 힘”으로 정의했느냐에 따라 sign convention이 달라지기 때문이야.

- SRBD에서 $\Gamma_i$ 는 보통 “지면 → 몸” 방향 힘 (upwards) 으로 잡고,
- joint torque 쪽에서는 “몸이 발을 통해 지면을 누르는 토크”를 쓸 때 반대 방향이어서

결국

$$
\tau_{\mathrm{st},i} = - J_i(q)^\top \Gamma_i
$$

가 되는 것. (어느 쪽 convention을 썼는지는 사소한 문제고, 일관성만 맞으면 됨.)

---

## 3\. 논문 전체 흐름에서 이 식이 하는 역할

너가 요약한 구조 그대로야:

### 1) SRBD MPC (SBS predictive controller)

- 현재 상태 $x_0$ 로부터
- 예측지평선 $N$ 동안
	- GRF 궤적 $\Gamma_j$
	- contact mode (gait timing) $\delta_j$  
		를 샘플 기반으로 최적화.
- 여기서 실제 로봇에 보낼 건 보통 **첫 스텝의 힘 $\Gamma_0$ , contact 상태 $\delta_0$**.

### 2) Leg Control Framework (Whole-Body 쪽)

한 control tick에서 하는 일:

1. **foothold 계산**
	SRBD 상태 & 원하는 속도로부터
	$$
	p_{f,i} = p_{\text{hip},i}
	         + \frac{T_{\text{st}}}{2} v_c^d
	         + \sqrt{\frac{p_{c,z}}{g}}(v_c - v_c^d)
	$$
	이런 식으로 **발 위치 레퍼런스** 생성.
2. **swing leg trajectory 생성**
	- 지금 swing인 다리 ( $\delta_{i}=0$ )에 대해서  
		lift-off → touchdown $p_{f,i}$ 를 잇는 cubic spline.
3. **stance leg torque 계산**
	- SRBD MPC가 준 GRF $\Gamma_i$ 를 받아서
	$$
	\tau_{\mathrm{st},i} = -J_i(q)^\top \Gamma_i
	$$
	- 즉 “이만큼의 발 힘을 만들도록 관절 토크를 걸어라” 라는 의미.
4. **swing leg torque 계산**
	- swing foot trajectory tracking을 위한 PD + 역기구학:
	$$
	\tau_{\mathrm{sw}} = J_{\text{sw}}(q)^\top f_{\text{sw,des}} + \text{(joint PD 등)}
	$$
5. stance + swing 토크 합쳐서 전체 $\tau$ 를 모터로 보냄.

---

## 4\. 한 줄로 요약

- **SRBD MPC**: “앞으로 이런 GRF를 써서 CoM을 이렇게 움직이고, 이런 타이밍으로 다리를 딛어라” 를 계획.
- **$\tau_{\mathrm{st}} = -J(q)^\top \Gamma$**:
	- 그 중에서 **stance 다리의 “원하는 GRF”를 실제 joint torque로 바꿔주는 변환**.
	- Jacobian transpose mapping (virtual work) 을 이용한 아주 전형적인 “힘 → 토크” 변환.

그러니까, 네가 적어둔 괄호 속 Leg control framework 요약에  
**“stance leg에 대해서는 $\tau_{\mathrm{st}} = -J(q)^\top\Gamma$ 로 SRBD에서 나온 GRF를 토크로 변환”**  
이라고 쓰면 정확해 👍

원하면, 이걸 네 OCP/계층 구조 그림에 맞게

- 상위: SRBD SBS-MPC OCP 식
- 하위: WBC/leg framework mini-QP or PD 규칙  
	으로 정리한 LaTeX 섹션을 만들어 줄게.

---

swing leg trajectory 생성 지금 swing인 다리 ( 𝛿 𝑖 = 0 δ i =0)에 대해서 lift-off → touchdown 𝑝 𝑓, 𝑖 p f,i 를 잇는 cubic spline. 그럼 이 과정이 언제 이루어지는거야? lift off일떄 매번 재계산해? 어차피 p\_i는 그냥 off line으로 구해지는거 아니야? 그리고 fsw,des 는 어디서 계산되서 나오는거야

---

좋은 포인트들만 골라서 딱 찌른 질문이네 😂  
하나씩 정리해볼게.

---

## 1\. Swing leg trajectory는 언제 만들어지냐?

이 논문(그리고 대부분의 legged controller)에서 각 다리는 대략 이런 **상태 머신** 을 갖고 있어:

- **Stance**: 지면에 닿아 있음 → $\delta_i = 1$
- **Swing**: 공중에 떠 있음 → $\delta_i = 0$

여기서 **swing trajectory 생성 시점** 은 보통:

> 👉 **그 다리가 Stance → Swing으로 바뀌는 순간 (lift-off 이벤트)**

즉, leg $i$ 에서

- 이전 컨트롤 루프에서 $\delta_i = 1$ (stance)
- 이번 루프에서 $\delta_i = 0$ (swing으로 바뀜)

이 타이밍이 “lift-off 순간”이고,  
**그 순간에 한 번 새 swing trajectory를 설계** 하는 게 보통 패턴이야.

### 그 때 하는 일

lift-off 시점 $t_0$ 에서:

1. 현재 발 위치:
	$$
	x_{f,i}(t_0) = \text{현재 발의 위치}
	$$
2. 다음 touchdown 시간:  
	gait에서 주어진 swing duration $T_{\text{sw}}$ 을 이용해서
	$$
	t_{\text{TD}} = t_0 + T_{\text{sw}}
	$$
3. MPC + leg control framework로부터 **목표 foothold** $p_{f,i}$ 계산  
	(이 논문에선 히유리스틱 수식으로 online 계산, 아래에서 다시 설명)
4. 이제 시간 구간 $[t_0, t_{\text{TD}}]$ 위에서
	$$
	x_{f,i}(t) \;\; \text{(position)}
	$$
	를 **cubic spline** 으로 설계:
	- 시작: $x_{f,i}(t_0)$ , $\dot x_{f,i}(t_0) \approx 0$
	- 끝점: $x_{f,i}(t_{\text{TD}}) = p_{f,i}$ , $\dot x_{f,i}(t_{\text{TD}}) \approx 0$
	- 중간에 한 번 z 방향으로 살짝 높이 띄워서 “발을 들어주는” 모양.

그리고 그 다음부터는 **매 control step마다 spline을 “평가만”** 해서,

$$
x_{f,i}^{\text{des}}(t),\;\dot x_{f,i}^{\text{des}}(t)
$$

를 읽어다가 swing leg PD control에 넣는 거고,  
**새 spline을 다시 fit하는 건 보통 다음 lift-off 때** 야.

> ✅ 정리:  
> swing trajectory는 **lift-off 때 한 번 설계** 하고,  
> 그 이후에는 그 궤적을 **시간에 따라 따라가기만** 한다.  
> (물론 disturbance adaptation 같은 걸 위해 mid-swing에서라도 다시 짤 수는 있지만, 이 논문 레벨에선 안 하는 듯)

---

## 2\. “어차피 pip\_i 는 offline으로 구하지 않나?” → 아님, online임

여기서 $p_{f,i}$ (foothold 위치)는 이렇게 정의되어 있었지:

$$
p_{f,i}
= p_{\text{hip},i}
+ \frac{T_{\text{st}}}{2} v_c^d
+ \sqrt{\frac{p_{c,z}}{g}} (v_c - v_c^d)
$$

이게 중요한데:

- 이 식 자체는 **알고리즘/규칙으로서 사전에(offline) 설계되어** 있지만,
- 그 안에 들어가는 값들은 전부 **online 값** 이야:
	- $p_{\text{hip},i}$ : 현재 로봇 상태 $q$ 로부터 계산된 hip 위치
	- $v_c$ : 현재 CoM 속도 (state estimator에서 오는 값)
	- $v_c^d$ : 사용자가 원하는 속도 command
	- $p_{c,z}$ : 현재 CoM 높이

즉, \*\*“룰은 offline, 실제 발 위치는 online로 업데이트”\*\*라고 보면 돼.

특히 이 논문에서 강조하는 포인트는:

- disturbance(외력) 때문에 $v_c$ 가 크게 틀어지면,
- 위 식에서 $(v_c - v_c^d)$ 항이 커져서
- **다음 step에서 발을 더 멀리/다르게 디디게 만들어서 균형 회복** 한다는 것.

그래서 $p_{f,i}$ 는 **각 step마다 새로 계산되는 online quantity** 가 맞고,  
lift-off 때 그 시점의 state와 gait timing으로 갱신된다.

---

## 3\. 그럼 fsw,desf\_{\\text{sw,des}} 는 어디서 나오냐?

내가 전에 예시로 적었던

$$
\tau_{\text{sw}} = J_{\text{sw}}(q)^\top f_{\text{sw,des}}
$$

여기서 $f_{\text{sw,des}}$ 는 **swing 발에 대해 “이 정도 가상의 힘으로 끌고 가고 싶다”** 라는  
**task-space PD** 에서 나오는 “가상 힘(virtual force)”라고 생각하면 돼.

예를 들어, swing 다리에 대해

- 원하는 발 위치: $x_{f,i}^{\text{des}}(t)$ (cubic spline 값)
- 현재 발 위치: $x_{f,i}(t)$
- 원하는 발 속도: $\dot x_{f,i}^{\text{des}}(t)$
- 실제 발 속도: $\dot x_{f,i}(t)$

이라 하면,

$$
f_{\text{sw,des}} = 
K_p \big(x_{f,i}^{\text{des}} - x_{f,i}\big)
+ K_d \big(\dot x_{f,i}^{\text{des}} - \dot x_{f,i}\big)
$$

같은 식으로 만들 수 있어. (여기서 $f$ 는 실제 물리적 힘이라기보단 “가상의 control wrench”)

그 다음에

$$
\tau_{\text{sw}} = J_{\text{sw}}(q)^\top f_{\text{sw,des}}
$$

을 써서 이 task-space PD를 joint torque로 변환하는 거고.

> ⚠️ 중요한 점  
> 이 논문에서 $f_{\text{sw,des}}$ 를 정확히 이 notation으로 쓰진 않았고,  
> 나는 “일반적인 legged WBC 패턴”을 설명하려고 쓴 기호야.  
> 실제 구현으로는:
> 
> - task-space PD + Jacobian transpose, 또는
> - 그냥 joint-space PD (발 위치 → joint IK → joint angle reference → PD)  
> 	둘 다 많이 쓰고, 이 논문은 후자에 가까운 “간단한 leg framework”를 쓰는 것 같아.

요약하자면:

- **stance leg**:
	- SRBD MPC에서 나온 GRF $\Gamma_i$ →  
		$\tau_{\text{st},i} = -J_i^\top \Gamma_i$ 로 바로 토크 산출.
- **swing leg**:
	- leg framework가 만든 swing trajectory $x_{f,i}^{\text{des}}(t)$ 를 따라가게  
		task-space PD 또는 joint-space PD를 써서 $\tau_{\text{sw}}$ 생성.
	- 그때 “내부적으로”는 위와 같은 $f_{\text{sw,des}}$ 를 쓰든 말든 구현 방식 차이.

---

## 4\. 전체 타임라인을 한 번에 묶어보면

한 control 주기(예: 500 Hz)마다:

1. **SBS MPC (SRBD)**:
	- 현재 상태 $x$ 받아서
	- $K$ 개의 샘플 $\theta_k$ 로 rollout → 최적 $\theta^\*$
	- 그 중 첫 step에 해당하는 $\Gamma_0^\*, \delta_0^\*$ 사용
2. **Gait / leg state update**:
	- 각 다리 i에 대해:
		- 이전에 $\delta_{i,\text{prev}} = 1$ , 이번에 $\delta_{i} = 0$ → lift-off 발생
			- → 새 swing trajectory fit:
				- 현재 발 위치 → 새 $p_{f,i}$ (online 계산) 까지의 cubic spline 생성
		- 이전에 $\delta_{i,\text{prev}} = 0$ , 이번에 $\delta_{i} = 1$ → touchdown
3. **Leg control framework**:
	- stance leg:
		- 해당 발에 대해 $\tau_{\text{st},i} = -J_i^\top \Gamma_i$
	- swing leg:
		- swing phase 진행률로 spline eval → $x_{f,i}^{\text{des}}(t),\dot x_{f,i}^{\text{des}}(t)$
		- PD (task-space 또는 joint-space)로 $\tau_{\text{sw},i}$ 계산
4. **전체 토크 조합해서 로봇 모터에 $\tau$ 전송**

---

## 한 줄 요약

- **swing trajectory** 는 **각 다리가 lift-off할 때마다 online으로 새로 만들고**,  
	그 이후에는 그 cubic spline을 따라가도록 PD를 건다.
- **foothold $p_{f,i}$** 는 offline 표가 아니라, **현재 CoM 상태 + 원하는 속도** 를 이용해서  
	**매 step online으로 계산되는 값** 이다.
- **$f_{\text{sw,des}}$** 는 “swing 다리를 이 궤적으로 끌고 가기 위한 가상 힘”으로,  
	보통 $K_p(x^{des}-x)+K_d(\dot x^{des}-\dot x)$ 같은 task-space PD에서 나온다고 보면 된다.

혹시 원하면,  
이걸 네 논문 스타일로

- “Swing Foot Trajectory Generation”
- “Leg Control Framework”

같은 섹션으로 LaTeX 수식+pseudo code로 정리해 줄게.

---

그럼 τst,i=−Ji⊤Γi이런 조인트 토크로 바꿀때 어떤 조인트( 힙 이 될수도 있고 종아리가 될수도 있고) 할것같은데.. 어떻게 되?

---

아주 좋은 포인트 짚었어 👍  
“ $\tau_{st,i} = -J_i^\top \Gamma_i$ 하면 **어떤 관절(힙? 무릎? 발목?)에 얼마씩 토크가 들어가는지** ” 감이 안 오는 거지?

핵심은:

> 🚩 **우리가 ‘골라서’ 힙만, 무릎만 넣는 게 아니고,  
> $J_i$ 의 구조에 따라 자동으로 힙/무릎/발목으로 나눠진다.**

조금만 차근차근 보자.

---

## 1\. 한 다리의 Jacobian이 뭘 의미하는지

다리 $i$ 의 joint vector를 이렇게 두자:

$$
q_i = 
\begin{bmatrix}
q_{\text{hip}} \\
q_{\text{knee}} \\
q_{\text{ankle}}
\end{bmatrix}
\in \mathbb R^{n_i}
$$

발 위치(foot position) $x_{f,i} \in \mathbb R^3$ 는

$$
x_{f,i} = c_i(q_i) \in \mathbb R^3
$$

이고, 여기에 대한 Jacobian:

$$
J_i(q_i) = \frac{\partial c_i}{\partial q_i}
\in \mathbb R^{3 \times n_i}
$$
- **행(row)** 3개 → 발 위치의 x,y,z
- **열(column)** $n_i$ 개 → 각각 한 joint에 대한 민감도

즉,

- $J_i$ 의 **j번째 열** = “ **j번째 관절을 조금 돌렸을 때 발이 어느 방향으로 얼마나 움직이는지** ”

---

## 2\. τi=−Ji⊤Γi\\tau\_i = -J\_i^\\top \\Gamma\_i 를 풀어서 보면

이제 contact force $\Gamma_i \in \mathbb R^3$ (발에 작용하는 GRF)가 있을 때,

$$
\tau_{st,i} = 
\begin{bmatrix}
\tau_{\text{hip}} \\
\tau_{\text{knee}} \\
\tau_{\text{ankle}}
\end{bmatrix}
= -J_i(q_i)^\top \Gamma_i
$$

행렬곱으로 쓰면:

$$
\tau_j = - J_{\cdot j}^\top \Gamma_i
$$

여기서 $J_{\cdot j}$ 는 \*\*j번째 관절에 해당하는 Jacobian의 열(column)\*\*이고,  
그 열과 힘 벡터 $\Gamma_i$ 의 내적(dot product)을 취한 게 그 관절 토크야.

해석하면:

> ▶ **발에 작용하는 힘 $\Gamma_i$ 에 대해,  
> 그 관절이 발을 얼마나 그 방향으로 “움직일 수 있는지”에 비례해서 토크가 걸린다.**

즉,

- 발 위치를 **해당 힘 방향으로 많이 움직일 수 있는 관절** → 큰 토크가 필요
- 거의 못 움직이게 하는 관절 → 토크 작게

그래서 “힙이 많이 기여하는 configuration”이면 힙 토크가 크게 나오고,  
“무릎이 더 유리한 configuration”이면 무릎 토크가 더 크게 나온다.  
**우리가 수동으로 관절을 선택하는 게 아니라,**  
**기구학적으로 자동 분배되는 구조** 야.

---

## 3\. 2D 다리 예제로 직관 잡기 (힙+무릎)

간단한 2-링크 planar leg (힙, 무릎만 있는 다리)를 떠올려 보자.  
(x,z 평면에서 발이 움직인다고 생각):

- 관절: $q = [q_1\; q_2]^\top$ (힙, 무릎)
- 발 위치:
	$$
	\begin{aligned}
	x_f &= l_1 \sin q_1 + l_2 \sin(q_1 + q_2)\\
	z_f &= -l_1 \cos q_1 - l_2 \cos(q_1 + q_2)
	\end{aligned}
	$$

Jacobian $J(q) = \frac{\partial (x_f,z_f)}{\partial(q_1,q_2)} \in \mathbb R^{2\times 2}$ :

$$
J(q) =
\begin{bmatrix}
\frac{\partial x_f}{\partial q_1} & \frac{\partial x_f}{\partial q_2} \\
\frac{\partial z_f}{\partial q_1} & \frac{\partial z_f}{\partial q_2}
\end{bmatrix}
=
\begin{bmatrix}
l_1\cos q_1 + l_2\cos(q_1+q_2) & l_2\cos(q_1+q_2)\\
l_1\sin q_1 + l_2\sin(q_1+q_2) & l_2\sin(q_1+q_2)
\end{bmatrix}
$$

이제 수직 GRF만 있다고 치고,

$$
\Gamma =
\begin{bmatrix}
0\\
F_z
\end{bmatrix}
$$

라고 하면,

$$
\begin{bmatrix}
\tau_{\text{hip}}\\
\tau_{\text{knee}}
\end{bmatrix}
= -J^\top \Gamma
=
-
\begin{bmatrix}
\frac{\partial x_f}{\partial q_1} & \frac{\partial z_f}{\partial q_1}\\
\frac{\partial x_f}{\partial q_2} & \frac{\partial z_f}{\partial q_2}
\end{bmatrix}
\begin{bmatrix}
0\\
F_z
\end{bmatrix}
=
-
\begin{bmatrix}
\frac{\partial z_f}{\partial q_1} F_z\\
\frac{\partial z_f}{\partial q_2} F_z
\end{bmatrix}
$$

즉,

- 힙 토크: $\tau_{\text{hip}} = -\frac{\partial z_f}{\partial q_1} F_z$
- 무릎 토크: $\tau_{\text{knee}} = -\frac{\partial z_f}{\partial q_2} F_z$

이 식만 봐도:

- 발의 z 좌표를 **힙으로 많이 움직일 수 있는 자세** → 힙 토크가 커지고
- 무릎이 z 방향에 더 민감하면 → 무릎 토크가 커짐

이라는 게 딱 보이지?

3D / 3DoF 다리(hip roll/pitch, knee)도 똑같이 가면 되고,  
Jacobian의 열 하나가 “각 관절이 foot 위치를 어느 방향으로 움직일 수 있는지”를 encode하고,  
그게 $\Gamma$ 랑 dot product 되면서 “각 관절별 필요한 토크”가 나오는 구조야.

---

## 4\. Full-body 관점에서 보면

실제로 구현은 보통 이렇게 해:

- 전체 joint vector $q \in \mathbb R^{n_\text{tot}}$
- stance 다리들의 Jacobian을 다 합쳐서
	$$
	J_{\text{st}}(q) \in \mathbb R^{3n_\text{st} \times n_\text{tot}}
	$$
	(각 발마다 3행, 전체 stance foot 개수만큼 블록으로 위에 쌓음)
- GRF를 한 벡터로
	$$
	\Gamma_{\text{st}} =
	\begin{bmatrix}
	\Gamma_1\\ \Gamma_2\\ \vdots
	\end{bmatrix}
	$$

그럼 전체 stance 관절 토크:

$$
\tau_{\text{st}} = -J_{\text{st}}(q)^\top \Gamma_{\text{st}}
$$

이 $\tau_{\text{st}}$ 벡터가 “힙, 무릎, 발목, 몸통, 거기에 연결된 모든 관절들”에 대해  
**필요한 토크가 자동으로 분배된 결과** 가 되는 거고,  
코드에서는 이걸 그대로 $\tau$ 명령(또는 WBC QP의 한 term)으로 집어넣는 거지.

---

## 5\. 결론 요약

- $\tau_{st,i} = -J_i^\top \Gamma_i$ 는  
	“ **발에 작용해야 할 힘 $\Gamma_i$ 를, 그 다리의 각 관절 토크로 바꿔주는 공식** ”.
- 어느 관절(힙/무릎/발목)에 얼마나 걸릴지는:
	- **기구학(Jacobian)** 에 의해 자동으로 결정됨.
	- 힘 방향과 각 관절이 만들어낼 수 있는 foot motion 방향이 잘 align된 관절일수록 더 큰 토크.
- 우리는 “힙만 써라, 종아리만 써라” 고 지정하지 않고,  
	$-J^\top \Gamma$ 결과를 그대로 쓰면, 힙/무릎/발목이 **알아서** 나눠 맡게 된다.

원하면,  
네가 쓰는 구체적인 Aliengo(혹은 ANYmal 스타일) 3-DoF 다리 (Hip ab/ad, Hip pitch, Knee) 기준으로  
Jacobian 구조를 그림/행렬 형태로 한 번 써서  
“이 GRF 방향일 때 어떤 관절이 주로 일을 한다”를 더 구체적으로 예시 들어줄 수도 있어.

---

c()의 정체가 뭐야 kinematicss?

---

좋아, 이제 **$c(\cdot)$ 의 정체를 까보자** 😄

앞에서 나온 이 식 기억나지?

$$
c(q): \mathbb{R}^{n_q} \to \mathbb{R}^3
$$

> 👉 **$c(q)$ 는 “로봇의 관절 상태 $q$ 를 넣으면, 특정 발(또는 접촉점)의 세계 좌표를 내놓는 *순수 기구학 함수* 야.**  
> 즉, 그냥 *forward kinematics*.

---

## 1\. qq 가 뭔데?

일반적으로 legged robot에서 $q$ 는:

$$
q =
\begin{bmatrix}
q_{\text{base}} \\
q_{\text{joints}}
\end{bmatrix}
$$
- $q_{\text{base}}$ : 로봇 몸통(바디)의 위치 + 자세 (예: $(x,y,z,\phi,\theta,\psi)$ )
- $q_{\text{joints}}$ : 각 다리의 관절각들 (hip, knee, ankle 등등 전부)

그래서 $q\in\mathbb{R}^{n_q}$ 전체가 “로봇의 현재 포즈”를 표현하는 generalized coordinates야.

---

## 2\. c(q)c(q) 는 정확히 뭐 하는 함수냐?

논문 문장 그대로였지:

> “…let $c(q):\mathbb{R}^{n_q} \to \mathbb{R}^3$ map the configuration of the robot to the world coordinates of the contact point…”

즉,

$$
c(q) = 
\begin{bmatrix}
x_{\text{contact}}(q)\\
y_{\text{contact}}(q)\\
z_{\text{contact}}(q)
\end{bmatrix}
$$

이건:

- “현재 로봇 상태 $q$ 에서, \*\*이 발(또는 이 손, 이 접촉점)\*\*이 월드 좌표계에서 어디 있냐?”

를 알려주는 함수야.

완전 전형적인 **forward kinematics**:

1. base pose에서 world로 가는 변환 $T_{\text{world}\leftarrow\text{base}}(q_{\text{base}})$
2. base에서 hip, hip에서 knee, knee에서 foot frame으로 가는 joint transform들 곱해서  
	$T_{\text{base}\leftarrow \text{foot}}(q_{\text{joints}})$
3. 둘을 곱해서
	$$
	T_{\text{world}\leftarrow\text{foot}}(q)
	= T_{\text{world}\leftarrow\text{base}}(q_{\text{base}})
	  \cdot T_{\text{base}\leftarrow\text{foot}}(q_{\text{joints}})
	$$
4. 그 변환에서 translation 부분만 뽑으면 → 그게 $c(q)$

그래서 실제 코드에서는 보통:

- Pinocchio면: `pinocchio.updateFramePlacement(model,data,foot_id);` → `data.oMf[foot_id].translation`
- RBDL면: `CalcBodyToBaseCoordinates(...)`
- MuJoCo면: `mj_fwdPosition` 후 `xpos[foot_body_id]`

이런 식으로 구현된 “한 줄짜리” 함수라고 보면 돼.

---

## 3\. 그럼 J(q)=∂c∂qJ(q) = \\frac{\\partial c}{\\partial q} 는?

$$
J(q) = \frac{\partial c(q)}{\partial q}
\in \mathbb{R}^{3 \times n_q}
$$
- $c(q)$ : “위치”
- $J(q)$ : “그 위치가 joint를 미세하게 움직였을 때 어떻게 변하는지”

그래서

- 속도 관계:
	$$
	\dot c(q) = J(q)\, \dot q
	$$
	(contact point의 선속도 = Jacobian × joint velocity)
- 힘/토크 관계 (아까 얘기한 거):
	$$
	\tau = -J(q)^\top \Gamma
	$$
	(접촉점에 작용해야 할 힘 $\Gamma$ → 그걸 만들기 위한 joint torque 분배)

---

## 4\. 아주 간단한 예제로 직관 잡기

예를 들어 2D planar leg (힙+무릎)만 있다고 치자:

$$
q =
\begin{bmatrix}
q_{\text{hip}}\\
q_{\text{knee}}
\end{bmatrix}
,\quad
c(q) =
\begin{bmatrix}
x_f(q)\\
z_f(q)
\end{bmatrix}
$$

이때 $c(q)$ 는 그냥

$$
\begin{aligned}
x_f(q) &= l_1 \sin q_{\text{hip}} + l_2 \sin(q_{\text{hip}}+q_{\text{knee}})\\
z_f(q) &= -l_1 \cos q_{\text{hip}} - l_2 \cos(q_{\text{hip}}+q_{\text{knee}})
\end{aligned}
$$

이런 forward kinematics 함수고,  
이걸 모아서

$$
c(q) =
\begin{bmatrix}
x_f(q)\\
z_f(q)
\end{bmatrix}
$$

라고 쓰는 거야.  
이걸 일반화해서 3D / full body / 특정 foot frame에 대한 위치를 반환하는 게 이 논문의 $c(q)$ .

---

## 5\. 정리 한 줄로

> ✅ **$c(q)$ 는 “기구학 함수 (forward kinematics)”다.**  
> 로봇의 generalized coordinates $q$ 를 넣으면,  
> “지금 이 contact point(발/손)가 world frame에서 어디 있지?”를 돌려주는 함수.

그래서:

- contact constraint 식에선 “발 위치가 지면 위에 있다”, “이전에 디딘 x,y를 유지한다”를 $c(q)$ 로 표현하고,
- Jacobian $J(q)$ 는 그 위치의 속도/힘 전달을 위해 쓰이고,
- $\tau = -J^\top \Gamma$ 로 GRF → joint torque 변환에 쓰이는 거지.

혹시 네가 실제 쓰는 robot (Aliengo, ANYmal 등) 기준으로  
“내 URDF에서 $c(q)$ 가 어떤 함수가 되는지” 를 Pinocchio 코드나 pseudo-code로 보여달라고 하면,  
아예 `computeFootPosition(q)` 같은 함수 형태로 만들어서 설명도 해 줄 수 있어.

2/2

---

그럼 지금의 프레임워크에서 inverse kinematics가 사용(혹은 그의 자코비안 )을 이용하는 경우가 있나

---

좋은 질문 나왔다 😊  
“지금 이 프레임워크에서 **역기구학(IK)이나 그 자코비안이 실제로 어디서 쓰이는지** ” 정리해볼게.

우리가 지금까지 얘기한 구조는 크게 두 레벨이었지:

1. **상위 레벨:** SRBD 기반 MPC / 샘플링 기반 SBS 컨트롤러
	- 상태: CoM 자세·속도 ( $p_c, v_c, \Phi, \omega$ )
	- 입력: GRF $\Gamma_i$ , contact schedule $\delta_i$
	- 👉 **여긴 관절각 $q$ 자체를 안 씀.** (즉 IK 필요 없음)
2. **하위 레벨:** Leg control framework / Whole-body control
	- 여기서 실제 joint torque $\tau$ 를 만든다
	- 이 레벨에서 **기구학, Jacobian, 필요하면 IK가 등장** 함

그래서 답을 한 줄로 말하면:

> 🔹 **MPC(SRBD/SBS)는 IK를 안 쓰고**,  
> 🔹 **Leg control / WBC 레벨에서 forward kinematics + Jacobian, 그리고 swing 다리 쪽에선 IK가 쓰인다.**

조금 더 구체적으로 나눠보자.

---

## 1\. SRBD MPC / SBS 컨트롤러 안에서는?

논문에서 쓴 모델:

$$
\dot x =
\begin{bmatrix}
\dot p_c\\
\dot v_c\\
\dot \Phi\\
\dot \omega
\end{bmatrix}
= f(x, \Gamma, \delta)
$$
- 이 모델은 “ **몸통 + CoM 동역학** ”만 봐.
- 각 다리의 자세(힙/무릎/발목 관절각 $q$ )는 **MPC 상태에 포함되지 않음**.
- MPC가 결정하는 건:
	- “각 발이 언제 stance/swing이냐?” → $\delta_i$ (contact schedule / gait timing)
	- “stance 발에 어떤 GRF를 걸어야 하냐?” → $\Gamma_i$

👉 그래서 **SRBD MPC 자체는 역기구학을 전혀 쓸 일이 없음.**  
(심지어 다리가 몇 DoF인지도 모르는 “추상화된 몸통 모델”이라고 보면 됨.)

---

## 2\. Leg control framework 에서 Jacobian이 하는 일

### (1) Stance leg: τst,i=−Ji⊤Γi\\tau\_{st,i} = -J\_i^\\top \\Gamma\_i

네가 적은 바로 그 식:

$$
\tau_{\text{st},i} = -J_i(q)^\top \Gamma_i
$$

여기서:

- $J_i(q) = \dfrac{\partial c_i}{\partial q_i} \in \mathbb R^{3\times n_i}$ :  
	i번째 발의 위치를 해당 다리 joint angle들에 대해 미분한 Jacobian (forward kinematics의 미분)
- $\Gamma_i \in \mathbb R^3$ : SRBD MPC가 결정한 그 발의 GRF

이건 “ **Cartesian 힘 → joint torque** ” 변환이야.

- 이건 **역기구학(inverse kinematics)는 아니고**,
- **기구학 Jacobian** 을 이용한 **힘/토크 매핑** 이야.

즉:

> “MPC가 ‘이 발에 이런 힘 넣어!’라고 하면,  
> 그걸 실제 힙/무릎/발목 토크로 분배하는 계산”

여기서는 **역기구학은 안 쓰이고**,  
**forward kinematics의 Jacobian만 사용** 된다고 보면 돼.

---

## 3\. Swing leg 쪽에서 IK가 등장하는 부분

네가 전에 정리했던 흐름:

> swing leg은
> 
> - 발 trajectory (cubic spline)
> - - 역기구학 + 발 trajectory tracking PD

이 부분이 바로 **inverse kinematics가 들어갈 자리** 야.

흐름을 다시 적어보면:

1. SRBD / SBS + leg framework가  
	“다음 step에서 이 발이 어디로 가야 한다” → $p_{f,i}^{\text{des}}(t)$  
	(cubic spline로 시간에 따른 발 위치 궤적 생성)
2. 이 $p_{f,i}^{\text{des}}(t)$ 는 **task-space (발 위치)** 에 있음  
	→ 로봇 joint space로 옮기려면 **IK 필요**
3. 보통 두 가지 방식 중 하나:

### 3-1. Explicit (joint-space) IK + PD

각 다리 $i$ 에 대해:

- 주어진 $p_{f,i}^{\text{des}}(t)$ 에 대해
	$$
	q_i^{\text{des}}(t) = \text{IK}_i\big(p_{f,i}^{\text{des}}(t)\big)
	$$
- 그걸 joint-space PD로 따라감:
	$$
	\tau_{\text{sw},i}
	= K_p (q_i^{\text{des}} - q_i)
	+ K_d (\dot q_i^{\text{des}} - \dot q_i)
	$$

이때 $\text{IK}_i$ 는:

- analytic IK (다리 구조가 단순하면 closed-form)
- 또는 numeric IK (Newton, Levenberg–Marquardt 등)

\*\*여기서가 바로 “진짜 IK”\*\*가 쓰이는 부분.

### 3-2. Jacobian 기반 velocity IK (WBC 스타일)

또는, “굳이 q\_des를 계산하지 말고, velocity level로 IK를 하자”는 방식도 있음:

- 발 속도 reference: $\dot x_{f,i}^{\text{des}}$ 를 만들고
	$$
	\dot q_i^{\text{des}} = J_i(q_i)^+\, \dot x_{f,i}^{\text{des}}
	$$
	(여기서 $J_i^+$ 는 pseudo-inverse)
- 그리고 joint velocity / acceleration tracking QP 또는 PD로 따라감.

이건 **Jacobian을 이용한 differential IK** 이고,  
WBC QP 안에서도 비슷한 개념으로 쓰임 (task-space error 최소화).

요약하면:

> 🔹 **Swing leg 제어에는**  
> – 발 위치 궤적 → joint angle 궤적: explicit IK  
> – 혹은 발 속도/가속도 제어: Jacobian-based IK  
> 가 쓰일 수 있음.

논문에서 “swing trajectory PD + IK” 같은 표현이 나오면 이걸 뜻한다고 보면 돼.

---

## 4\. Whole-Body Control(WBC) 관점에서도 사실상 “온라인 IK”

Kinodynamic contact planner + WBC 구조를 보면:

- 상위: centroidal / SRBD / kinodynamic planner (MPC / SBS 등)
- 하위: WBC QP

WBC QP는 보통 이런 식:

$$
\min_{\ddot q, \tau, F} 
\quad
\sum_{\text{tasks}} \|J_{\text{task}} \ddot q + \dot J_{\text{task}} \dot q - \ddot x_{\text{task}}^{\text{des}}\|^2
\quad
\text{s.t. dynamics, friction, torque limits, etc.}
$$

여기서:

- $J_{\text{task}}$ 들이 다 Jacobian (base orientation, CoM, feet, etc.)
- 이 QP가 \*\*“joint-space에서 task-space 요구를 만족시키는 q, τ 를 찾는 것”\*\*이니까,
- 수학적으로는 \*\*매 타임스텝마다 “numerical IK + dynamics + constraints”\*\*를 푸는 셈이야.

그러니까:

> WBC는 전통적인 “닫힌형식 IK 함수”는 안 쓸 수 있지만,  
> “Jacobian 기반의 general한 IK”를 QP 형태로 **항상 돌리고 있는 것** 이라고 봐도 된다.

---

## 5\. 최종 정리

**지금 우리가 보고 있는 이 프레임워크에서:**

1. **SRBD MPC / SBS predictive controller**
	- CoM + GRF + contact schedule만 다룸
	- 👉 **역기구학 안 씀**, joint도 모름
2. **Leg control framework / WBC**
	- Stance leg:
		- $\tau_{st,i} = -J_i^\top \Gamma_i$
		- 👉 forward kinematics의 Jacobian 사용 (GRF → joint torque)
	- Swing leg:
		- 발 위치/궤적 $p_{f,i}^{\text{des}}(t)$ 생성 후
			- explicit IK로 $q_i^{\text{des}}(t)$ 구해서 PD로 추종
			- 또는 Jacobian 기반 velocity/acceleration IK
		- 👉 **여기서 inverse kinematics / Jacobian 둘 다 등장 가능**
3. WBC QP 전체적으로 보면:
	- 여러 task Jacobian을 써서,
	- 사실상 “constraints까지 포함한 고급 numerical IK”를 매 control step마다 푸는 구조.

---

만약 너가 다음 단계로:

- “Aliengo 다리 하나 기준으로 explicit IK 식을 쓰고 싶다”
- “Jacobian 기반 velocity IK를 코드(WBC QP 말고 단일 다리 기준)로 보고 싶다”

하면, 2D 예제든 3D hip-roll/hip-pitch/knee 다리든 골라서,  
그대로 써서 보여줄게 (수식 + pseudo-code로).

---

그럼 이 논무에 쓰이는 MPC의 cost 함수를 적분형태로 알려줘

---

좋아, 이제 이 논문에서 쓰는 MPC/SBS 쪽 **코스트를 “연속시간 적분형”으로** 써보자 😊

논문에서 명시한(Results 섹션) 1-스텝 코스트는

$$
J_k = (x_k - x_k^r)^\top Q (x_k - x_k^r)
     + (u_k - u_k^r)^\top R (u_k - u_k^r)
$$

이고, 가이트 최적화까지 쓸 때는

$$
J_k = (x_k - x_k^r)^\top Q (x_k - x_k^r)
     + (u_k - u_k^r)^\top R (u_k - u_k^r)
     + \rho\,(\theta_{1,k} - \theta_1^r)^2
$$

이렇게 한 스텝에 대한 비용을 정의해.  
여기서

- $x_k$ : SRBD 상태 $(p_c, v_c, \Phi, \omega)$
- $u_k$ : 입력 (여기선 주로 GRF $\Gamma$ 와 contact 관련 변수들)
- $x_k^r, u_k^r$ : 참조(원하는 CoM 궤적, 원하는 GRF 등)
- $\theta_{1,k}$ : 그 스텝에서의 **스텝 주파수 $f_s$** 파라미터
- $\theta_1^r = f_s^{n}$ : 에너지 효율적인 nominal gait의 주파수
- $Q \succeq 0, R \succ 0, \rho > 0$ : 가중치

---

## 1\. 연속시간 적분형 MPC 코스트

시간 구간을 $t \in [0, T]$ 라 하고,  
연속시간 상태/입력 궤적을 $x(t), u(t)$ , 참조를 $x^r(t), u^r(t)$ 라고 쓰면  
논문에서 쓰는 **기본 tracking cost** 는 적분형으로

$$
J_{\text{track}}
\;=\;
\int_0^T
\Big[
  (x(t) - x^r(t))^\top Q (x(t) - x^r(t))
  +
  (u(t) - u^r(t))^\top R (u(t) - u^r(t))
\Big]\,dt
$$

이라고 쓸 수 있어.  
(실제 구현에서는 $\Delta t = 0.02$ 로 디스크리트화해서 $\sum_{k=0}^{N-1} \ell(x_k,u_k)\Delta t$ 형태고, $\Delta t$ 는 상수라서 보통 뺀 채로 쓰는 것뿐.)

---

## 2\. 가이트 주파수(stepping frequency)까지 포함한 적분형

가이트 적응(gait frequency adaptation)을 쓸 때는,  
스텝 주파수 파라미터 $\theta_1(t) \approx f_s(t)$ 를 시간에 따른 함수로 생각하고,  
nominal 주파수 $\theta_1^r = f_s^n$ 에서 멀어지는 걸 벌점 주는 항을 추가하면

$$
J_{\text{gait}}
\;=\;
\int_0^T
\rho\,\big(\theta_1(t) - \theta_1^r\big)^2\,dt
$$

라고 쓸 수 있어.

그래서 **전체 연속시간 OCP의 코스트 함수** 는

$$
\boxed{
J
=
\int_0^T
\Big[
  (x(t) - x^r(t))^\top Q (x(t) - x^r(t))
  +
  (u(t) - u^r(t))^\top R (u(t) - u^r(t))
  +
  \rho\,(\theta_1(t) - \theta_1^r)^2
\Big]\,dt
}
$$

이런 형태라고 보면 돼.  
(가이트 적응을 안 쓸 때는 마지막 항만 빼면 되고.)

---

## 3\. 이걸 디스크리트 MPC / SBS에서 어떻게 쓰냐?

실제 논문에서는:

- horizon 길이 $N=12$ , 샘플링 타임 $\Delta t = 0.02$
- SBS/MPPI/Naive, acados NMPC 모두 **같은 형태의 quadratic stage cost** 를 씀
- 적분은
	$$
	J \approx
	\sum_{k=0}^{N-1}
	\Big[
	(x_k - x_k^r)^\top Q (x_k - x_k^r)
	+ (u_k - u_k^r)^\top R (u_k - u_k^r)
	+ \rho (\theta_{1,k} - \theta_1^r)^2
	\Big]\,\Delta t
	$$
	이렇게 근사되고, $\Delta t$ 를 생략해서 그냥 “스텝 코스트의 합”으로 구현.

즉, 네가 수식으로 “이 논문 MPC cost를 적분형으로 써봐라” 라고 하면  
위 박스 친 식이 딱 그 continuous-time 버전이라고 생각하면 된다.

---

자 이건 이제 wholebody (두번쨰 그림의 오른쪽: 너의설명은:2. 오른쪽: Contact Planner + Whole-Body MPC 오른쪽은 contact planner는 순수 기구학(kinematic) 수준에서 “어느 발이 어디에 언제 닿을지”만 줌 그 다음 MPC 자체가 full rigid-body + contact dynamics를 다 보는 Whole-Body MPC. 여기서는 진짜 OCP의 상태가 로봇 전신 상태가 됨. 2.1 상태 / 입력 상태 𝑥 𝑘 = \[ 𝑞 𝑘 𝑣 𝑘 \] ∈ 𝑅 2 𝑛 𝑞 x k =\[ q k v k \]∈R 2n q 𝑞 𝑘 q k: generalized coordinates (base pose + joint angles) 𝑣 𝑘 v k: generalized velocities 결정변수 joint torques 𝜏 𝑘 ∈ 𝑅 𝑛 𝜏 τ k ∈R n τ 접촉력(또는 wrench) 𝜆 𝑘 λ k (모든 stance 발의 GRF를 모아서) 2.2 다물체 + contact dynamics (이산화) 연속시간 식: 𝑀 ( 𝑞 ) 𝑣 ˙ + ℎ ( 𝑞, 𝑣 ) = 𝑆 ⊤ 𝜏 + 𝐽 𝑐 ( 𝑞 ) ⊤ 𝜆, 𝑞 ˙ = 𝑣, M(q) v ˙ +h(q,v) q ˙ =S ⊤ τ+J c (q) ⊤ λ, =v, 𝑀 ( 𝑞 ) M(q): 관성행렬 ℎ ( 𝑞, 𝑣 ) h(q,v): 코리올리/중력 등 𝑆 S: actuated joint 선택 행렬 𝐽 𝑐 ( 𝑞 ) J c (q): stance 발 contact Jacobian 𝜆 λ: contact wrench (모든 발) 이를 forward Euler로 이산화하면: 𝑞 𝑘 + 1 = 𝑞 𝑘 + Δ 𝑡   𝑣 𝑘, 𝑀 ( 𝑞 𝑘 ) 𝑣 𝑘 + 1 − 𝑣 𝑘 Δ 𝑡 + ℎ ( 𝑞 𝑘, 𝑣 𝑘 ) = 𝑆 ⊤ 𝜏 𝑘 + 𝐽 𝑐 ( 𝑞 𝑘 ) ⊤ 𝜆 𝑘. q k+1 M(q k ) Δt v k+1 −v k +h(q k,v k ) =q k +Δtv k, =S ⊤ τ k +J c (q k ) ⊤ λ k. => 이걸 𝑥 𝑘 + 1 = 𝑓 wb ( 𝑥 𝑘, 𝜏 𝑘, 𝜆 𝑘 ) x k+1 =f wb (x k,τ k,λ k ) 로 묶어 쓸 수 있음. 2.3 contact / torque / joint 제약 Contact planner가 이미 시간별 stance/swing 패턴과 각 발 patch 𝑃 𝑖, 𝑘 P i,k 를 줬다고 하면, stance foot 𝑗 ∈ 𝑆 𝑘 j∈S k 에 대해서 holonomic 제약 (발이 지면에 붙어 있게) 𝑐 𝑗 ( 𝑞 𝑘 ) = 𝑝 ˉ 𝑗, 𝑘 ∈ 𝑃 𝑗, 𝑘, c j (q k )= p ˉ j,k ∈P j,k, 여기서 𝑐 𝑗 ( 𝑞 ) c j (q)는 발 위치 FK. 마찰 제약 (각 stance foot 힘 𝜆 𝑗, 𝑘 λ j,k ) 𝜆 𝑗, 𝑘 ∈ 𝐾 𝑗 (마찰원뿔, 단측) λ j,k ∈K j (마찰원뿔, 단측) swing foot 𝑗 ∉ 𝑆 𝑘 j∈ / S k 에 대해서는 𝜆 𝑗, 𝑘 = 0, λ j,k =0, 필요하다면 swing reference 궤적 추종 term을 비용에 넣어줌. 토크/조인트 한계: 𝜏 min ⁡ ≤ 𝜏 𝑘 ≤ 𝜏 max ⁡, 𝑞 min ⁡ ≤ 𝑞 𝑘 ≤ 𝑞 max ⁡. τ min ≤τ k ≤τ max,q min ≤q k ≤q max. 2.4 비용함수 예를 들어 𝑁 wb N wb horizon 동안 전신 상태/토크를적게 쓰는 MPC: min ⁡ { 𝑥 𝑘, 𝜏 𝑘, 𝜆 𝑘 } ∑ 𝑘 = 0 𝑁 wb − 1 ( ∥ 𝑞 𝑘 − 𝑞 𝑘 r e f ∥ 𝑄 𝑞 2 + ∥ 𝑣 𝑘 − 𝑣 𝑘 r e f ∥ 𝑄 𝑣 2 + ∥ 𝜏 𝑘 ∥ 𝑅 𝜏 2 ) + ∥ 𝑞 𝑁 wb − 𝑞 𝑁 wb r e f ∥ 𝑄 𝑓 2. {x k,τ k,λ k } min k=0 ∑ N wb −1 (∥q k −q k ref ∥ Q q 2 +∥v k −v k ref ∥ Q v 2 +∥τ k ∥ R τ 2 )+∥q N wb −q N wb ref ∥ Q f 2. 여기서 reference는 보통 상체/CoM 궤적, contact planner가 준 발 위치/타이밍, 원하는 진행 속도 같은 걸 inverse kinematics/centroidal 역해석으로 만들어서 사용. 2.5 전체 OCP (오른쪽 구조의 Whole-Body MPC) min ⁡ { 𝑥 𝑘, 𝜏 𝑘, 𝜆 𝑘 } 𝐽 wb s.t. 𝑞 𝑘 + 1 = 𝑞 𝑘 + Δ 𝑡   𝑣 𝑘, 𝑀 ( 𝑞 𝑘 ) 𝑣 𝑘 + 1 − 𝑣 𝑘 Δ 𝑡 + ℎ ( 𝑞 𝑘, 𝑣 𝑘 ) = 𝑆 ⊤ 𝜏 𝑘 + 𝐽 𝑐 ( 𝑞 𝑘 ) ⊤ 𝜆 𝑘, 𝑐 𝑗 ( 𝑞 𝑘 ) = 𝑝 ˉ 𝑗, 𝑘, 𝑗 ∈ 𝑆 𝑘 (stance foot holonomic), 𝜆 𝑗, 𝑘 ∈ 𝐾 𝑗, 𝑗 ∈ 𝑆 𝑘, 𝜆 𝑗, 𝑘 = 0, 𝑗 ∉ 𝑆 𝑘, 𝜏 min ⁡ ≤ 𝜏 𝑘 ≤ 𝜏 max ⁡, 𝑞 min ⁡ ≤ 𝑞 𝑘 ≤ 𝑞 max ⁡, 𝑥 0 = 𝑥 ^ ( 𝑡 ). {x k,τ k,λ k } min s.t. J wb q k+1 =q k +Δtv k, M(q k ) Δt v k+1 −v k +h(q k,v k )=S ⊤ τ k +J c (q k ) ⊤ λ k, c j (q k )= p ˉ j,k,j∈S k (stance foot holonomic), λ j,k ∈K j,j∈S k, λ j,k =0,j∈ / S k, τ min ≤τ k ≤τ max, q min ≤q k ≤q max, x 0 = x ^ (t). 이게 오른쪽 붉은 블록 구조가 의미하는 “Whole-Body MPC”를 수학적으로 쓴 형태라고 보면 돼. (stance/swing 패턴과 contact patch는 위쪽 Contact Planner에서 와서 파라미터처럼 들어가고, MPC는 full model + contact까지 다 보고 토크를 직접 최적화.)) 을 더 자세히 알아보자. 첫번쨰 내가 올린 사진에서 디멘션이랑 동역학이 잘 정의되어있는지 알려줘

---

응, 지금 네가 쓴 식은 **Whole-Body MPC** 프레임워크로 거의 교과서적으로 잘 쓰고 있는 형태야.  
하나씩 차근차근 디멘션이랑 의미를 체크해볼게.

---

## 1\. 연속 시간 동역학 식

네가 쓴 식:

$$
M(q)\dot v + h(q,v) = S^\top \tau + J_c(q)^\top \lambda,
\qquad
\dot q = v,
$$

그리고

$$
x = (q,\dot q),\qquad 
q\in SE(3)\times \{\theta_i\}_{1}^{N},
\qquad
u = (\tau,\lambda).
$$

여기서 표기만 조금 정리해서 쓰면

- 보통 $v = \dot q$ 라고 두니까  
	$\dot v = \ddot q$ 이고,
- 상태는 $x = (q, v)$ 로 보는 게 깔끔해.

그래서

$$
\boxed{
\begin{aligned}
M(q)\dot v + h(q,v) &= S^\top \tau + J_c(q)^\top \lambda,\\
\dot q &= v,\\
x &= (q,v),\\
u &= (\tau,\lambda).
\end{aligned}
}
$$

이렇게 정리하면 된다.

---

## 2\. 각 변수의 차원 (dimension) 체크

먼저 generalized coordinate 개수부터 정의하자.

- 베이스(몸통) pose: $SE(3)$
	- 로컬 좌표로 쓰면 보통 $\mathbb R^6$ (위치 3 + roll-pitch-yaw 3)
	- 또는 quaternion 쓰면 $\mathbb R^7$ 이지만, 결국 `n_base` 로 하나 잡으면 됨.
- 관절 각도: $\theta_i,\, i=1,\dots,N$

그래서

- 총 generalized 좌표 차원:
	$$
	n_q = n_{\text{base}} + N.
	$$
- 그에 맞춰
	$$
	q \in \mathbb R^{n_q},\quad v = \dot q \in \mathbb R^{n_q}.
	$$

### 2.1. 동역학 항

- $M(q) \in \mathbb R^{n_q\times n_q}$ (관성 행렬)
- $h(q,v) \in \mathbb R^{n_q}$ (코리올리 + 중력 + 기타 bias)
- $\dot v \in \mathbb R^{n_q}$

⇒ $M(q)\dot v + h(q,v) \in \mathbb R^{n_q}$ .

### 2.2. 토크, contact selection

- 실제 모터 수 = $n_\tau = N$ (보통 관절 수와 같다고 보자)
- $\tau \in \mathbb R^{n_\tau}$ .

selection matrix $S$ 는

- $S\in\mathbb R^{n_\tau \times n_q}$ ,
- 그래서 $S^\top \in\mathbb R^{n_q\times n_\tau}$ ,
- $$
	S^\top \tau \in\mathbb R^{n_q},
	$$
	→ generalized torque로 들어가는 항.

이건 보통 “관절에만 토크가 걸리고 베이스에는 direct torque 입력이 없다”는 걸 의미.

### 2.3. 컨택트 Jacobian / GRF

stance인 발들이 여러 개 있을 때:

- stance 발 개수 = $n_f$
- 점 접촉(point contact)이라고 하면 각 발당 힘이 3D ( $f_x,f_y,f_z$ )  
	⇒ 전체 contact force 벡터 차원
	$$
	n_\lambda = 3 n_f
	$$
- $\lambda \in \mathbb R^{n_\lambda}$ .

그에 대응하는 contact Jacobian:

- $J_c(q) \in \mathbb R^{n_\lambda \times n_q}$
	- (각 발의 Jacobian을 위에서 차곡차곡 쌓은 형태)
- 그러면
	$$
	J_c(q)^\top \lambda \in \mathbb R^{n_q}
	$$
	이고, generalized contact 힘으로 들어감.

**\=> 오른쪽 전체 $S^\top\tau + J_c^\top\lambda \in \mathbb R^{n_q}$**  
좌변과 차원이 완전히 일치하므로 식은 잘 맞음.

---

## 3\. 상태/입력 공간

네가 쓴 것 정리해서 쓰면

$$
\begin{aligned}
x &= (q,v) \in \mathbb R^{2n_q}, \\
q &\in SE(3) \times \mathbb R^{N}
\quad\text{(수학적으로는 configuration manifold)},\\
u &= (\tau,\lambda) \in \mathbb R^{n_\tau + n_\lambda}.
\end{aligned}
$$
- 수학적으로는 $x\in TQ$ (tangent bundle)라고 쓰는 게 정확하지만,  
	실 구현에서는 그냥 $\mathbb R^{2n_q}$ 로 flatten 한 거라서 이 정도 표기는 충분히 OK.

---

## 4\. Whole-Body MPC 관점에서 봤을 때

이걸 Time step $\Delta t$ 로 이산화하면 (예: forward Euler)

$$
\begin{aligned}
q_{k+1} &= q_k + \Delta t\, v_k,\\
v_{k+1} &= v_k + \Delta t\, M(q_k)^{-1}\big(S^\top\tau_k + J_c(q_k)^\top \lambda_k - h(q_k,v_k)\big),
\end{aligned}
$$

⇒

$$
x_{k+1} = f_{\text{wb}}(x_k, \tau_k, \lambda_k)
$$

이 되고, 바로 오른쪽 그림의 “Whole-Body MPC” 에서 쓰이는 dynamics가 된다.

Contact planner가 미리

- 어느 시점에 어떤 발이 stance인지/swing인지,
- stance인 발의 발판 patch $P_{i,k}$ ,

를 줬다고 치면 Whole-Body MPC는

- 지금 네가 쓴 이 full rigid-body dynamics,
- 발 위치 제약 $c_j(q_k)=\bar p_{j,k} \in P_{j,k}$ ,
- 마찰원뿔 제약 $\lambda_{j,k}\in K_j$ ,
- 토크/조인트 한계

등을 모두 포함한 OCP를 푸는 구조가 맞다.

---

## 5\. 결론 – 네 식이 맞는지?

정리하면:

- **동역학 구조**: 완전히 standard rigid-body + contact dynamics 형태이고 맞다.
- **차원**:
	- $q\in\mathbb R^{n_q}, v\in\mathbb R^{n_q}$
	- $M\in\mathbb R^{n_q\times n_q}, h\in\mathbb R^{n_q}$
	- $\tau\in\mathbb R^{n_\tau}, S\in\mathbb R^{n_\tau\times n_q}\Rightarrow S^\top\tau\in\mathbb R^{n_q}$
	- $\lambda\in\mathbb R^{n_\lambda}, J_c\in\mathbb R^{n_\lambda\times n_q}\Rightarrow J_c^\top\lambda\in\mathbb R^{n_q}$
- **상태/입력 정의** 도 Whole-Body MPC 관점에서 자연스럽다.  
	(표기만 $x=(q,v)$ 로 살짝 통일해 주면 더 깔끔.)

그래서 지금 첫 번째 그림에 적어둔 수학적 정의는 **“오른쪽 붉은 블록의 Whole-Body MPC”를 표현하기에 충분히 정확하게 잘 써진 상태** 라고 생각해도 된다 👍

필요하면 지금 이 연속계에서 바로 내가 앞에서 써준 OCP 포맷(비용 + 제약들)까지 한 번에 정리해서 LaTeX로 만들어 줄 수도 있어.

---

이건 어떄? 틀린거야?

---

거의 맞는데, **완전히 틀린 건 아니고 notation을 조금만 다듬으면 더 깨끗해져** 😊

네 식:

$$
M(q)\dot v + h(q,v) = S^\top\tau + J_c(q)^\top\lambda,\quad
\dot q = v,
$$
$$
x = (q,\dot q),\qquad q\in SE(3)\times\mathbb R^N,
$$
$$
u = (\tau,\lambda)\in\mathbb R^N\times\mathbb R^{12}
$$

에 대해 하나씩 보자.

---

### 1\. 동역학 부분

- $M(q)\dot v + h(q,v) = S^\top\tau + J_c(q)^\top\lambda$
- $\dot q = v$

여기서 **$v = \dot q$** 라고 쓴 것이니까,  
상태를 쓸 때는

$$
x = (q,v)
$$

라고 쓰는 게 더 자연스럽고 앞뒤도 안 헷갈려.

수식 자체는 차원도 맞고 OK.

---

### 2\. 상태 xx 의 정의

$$
q \in SE(3)\times \mathbb R^N
$$
- $SE(3)$ : base pose (위치 + 자세)
- $\mathbb R^N$ : $N$ 개의 조인트 각도

⇒ 이 표기 자체는 **로봇 configuration manifold를 나타내는 의미로는 적절** 해.

조금 더 정리하면

$$
Q = SE(3)\times \mathbb R^N,\quad
x = (q,v)\in TQ \simeq \mathbb R^{2(n_{\text{base}}+N)}
$$

이런 식으로도 쓸 수 있음.

---

### 3\. 입력 uu 의 정의

$$
u = (\tau,\lambda)\in\mathbb R^N\times\mathbb R^{12}
$$
- $\tau\in\mathbb R^N$ : $N$ 개의 조인트 토크
- $\lambda\in\mathbb R^{12}$ : 4발 × 3D GRF (점 접촉 가정) → 맞는 설정

차원도 맞고 의미도 OK야.  
보통 논문에서는

$$
u \in\mathbb R^{N+12}
$$

라고 하나로 합쳐 쓰는 경우가 많다는 것만 참고.

---

### 4\. 내가 추천하는 깔끔 버전

완전히 정리해서 쓰면 예를 들어:

이 정도면 **Whole-Body MPC용 full rigid-body + contact 모델의 상태/입력 정의로 완전히 문제없고, 리뷰어가 봐도 자연스러운 수준** 이야 👍

---

음 이제 contact 부분으로 가야되는데 어떤논문은 $$ M(q) a+h(q, v)-J^{\\mathrm{T}}(q) \\lambda=S^{\\mathrm{T}} u, $$ where $M(q) \\in \\mathbb{R}^{n \\times n}$ denotes the inertia matrix, $h(q, v) \\in \\mathbb{R}^n$ encompasses the Coriolis, centrifugal, and gravitational terms, $J(q) \\in \\mathbb{R}^{n\_\\lambda \\times n}$ denotes the stack of the contact Jacobians, and $S \\in \\mathbb{R}^{m \\times n}$ denotes the selection matrix. We assume that $J(q)$ is non-singular throughout this paper. Because the contact sequence is provided, we can treat the contact constraints as a bilateral constraint of the form $$ \\mathbf{p}(q)=0, $$ where $\\mathbf{p}(q) \\in \\mathbb{R}^{n\_\\lambda}$ is the stack of the positions (and includes rotations for surface contacts) of the active contact frames. Furthermore, instead of considering (2) over a time interval, we consider the constraint on the frame acceleration the over the time interval \[25\]: $$ \\mathbf{a}(q, v, a):=\\ddot{\\mathbf{p}}+2 \\alpha \\dot{\\mathbf{p}}+\\beta^2 \\mathbf{p}=J(q) a+\\mathbf{b}(q, v), $$ where $\\alpha$ and $\\beta$ are weight parameters, and we define $$ \\mathbf{b}(q, v):=\\dot{J}(q, v) v+2 \\alpha J(q) v+\\beta^2 \\mathbf{p}(q). $$ Then the original position constraint (2) is satisfied over the time interval provided that (2) and the equality constraint on the contact velocity, $$ \\dot{\\mathbf{p}}(q, v)=J(q) v=0 $$ are satisfied at some points in the interval \[26\]. Equation (3) is reduced to twice the time derivative of (2) with $\\alpha=\\beta=$ 0; however, the constraint violation of the original position constraint (2) can be accumulated because of the numerical computation. $\\alpha=\\beta>0$ is typically chosen to stabilize the violation of the original constraint (2). By combining (1) and (3), we obtain the contact-consistent forward dynamics: $$ \\left\[\\begin{array}{c} a \\\\ -\\lambda \\end{array}\\right\]=\\left\[\\begin{array}{cc} M(q) & J^{\\mathrm{T}}(q) \\\\ J(q) & O \\end{array}\\right\]^{-1}\\left\[\\begin{array}{c} S^{\\mathrm{T}} u-h(q, v) \\\\ -\\mathbf{b}(q, v) \\end{array}\\right\]. $$ 이렇게 말하고 어떤논문은 Following the works of \[30\], \[31\] and assuming nonslippage condition (from which it results that contact acceleration is null), the rigid contact dynamics of the multibody system is described by the Karush-Kuhn-Tucker (KKT) conditions: $$ \\left\[\\begin{array}{cc} \\boldsymbol{M}(\\boldsymbol{q}) & \\boldsymbol{J}\_c(\\boldsymbol{q})^{\\top} \\\\ \\boldsymbol{J}\_c(\\boldsymbol{q}) & \\mathbf{0} \\end{array}\\right\]\\left\[\\begin{array}{c} \\ddot{\\boldsymbol{q}} \\\\ -\\boldsymbol{\\lambda} \\end{array}\\right\]=\\left\[\\begin{array}{c} \\boldsymbol{S}^{\\top} \\boldsymbol{\\tau}-\\boldsymbol{b}(\\boldsymbol{q}, \\dot{\\boldsymbol{q}}) \\\\ -\\dot{\\boldsymbol{J}}\_c(\\boldsymbol{q}) \\dot{\\boldsymbol{q}} \\end{array}\\right\], $$ 이렇게 말하는데 뭐가 맞아?

---

둘 다 “틀렸다/맞다”의 관계가 아니라, **같은 기본식에서 나온 두 가지 버전** 이라고 보면 돼요.  
차이는:

- 첫 번째: **Baumgarte stabilization을 쓴 가속도–레벨 제약**
- 두 번째: $\ddot p = 0$ 만 쓰는 **순수한 가속도–레벨 접촉 제약** (KKT form)

하나씩 풀어서 보자.

---

## 1\. 공통 출발점: holonomic 접촉 제약

기본 동역학은 둘 다 같아요:

$$
M(q)a + h(q,v) = S^\top u + J(q)^\top \lambda
$$

(다른 논문에서는 $a = \ddot q,\, v = \dot q,\, h=b$ 이런 notation 차이만 있음)

접촉이 미끄러지지 않고 붙어있다고 가정하면 (rigid, no–slip):

1. **위치 제약**
	$$
	p(q) = 0
	$$
2. 시간 한 번 미분 → **속도 제약**
	$$
	\dot p(q,v) = J(q)v = 0
	$$
3. 다시 미분 → **가속도 제약**
	$$
	\ddot p(q,v,a)
	= J(q)a + \dot J(q,v)v = 0
	$$

이게 “contact acceleration is null” 가정에서 나오는 표준 식이에요.

이걸 동역학과 함께 쓰면:

$$
\begin{bmatrix}
M(q) & J(q)^\top \\
J(q) & 0
\end{bmatrix}
\begin{bmatrix}
a \\ -\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top u - h(q,v)\\
-\dot J(q,v)v
\end{bmatrix}
$$

이게 두 번째 논문이 쓴 **KKT form** 그대로죠.

---

## 2\. 첫 번째 논문: Baumgarte stabilization 들어간 버전

첫 번째 논문에서는

$$
p(q)=0
$$

대신에, **Baumgarte stabilization** 이라는 걸 써서:

$$
a_p(q,v,a)
:= \ddot p + 2\alpha \dot p + \beta^2 p
= J(q)a + \underbrace{\dot J(q,v)v + 2\alpha J(q)v + \beta^2 p(q)}_{b(q,v)}
$$

라고 정의하고, 이를

$$
a_p(q,v,a) = 0
$$

으로 두는 거죠.  
즉,

$$
J(q)a + b(q,v) = 0
\quad\Longrightarrow\quad
J(q)a = -b(q,v)
$$

여기서

$$
b(q,v)=\dot J v + 2\alpha Jv + \beta^2 p(q)
$$

이고, $\alpha,\beta>0$ 를 잘 잡으면

- $p(q)$ , $\dot p(q,v)$ 가 조금 틀어져도
- 시간이 지나면서 $\rightarrow 0$ 로 “돌아오게” 만드는 **안정화 항(스프링+댐핑 같은 역할)** 을 추가하는 효과가 있어요.

이걸 동역학과 합치면:

$$
\begin{bmatrix}
M(q) & J(q)^\top \\
J(q) & 0
\end{bmatrix}
\begin{bmatrix}
a \\ -\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top u - h(q,v)\\
- b(q,v)
\end{bmatrix}
$$

즉, **행렬 구조는 KKT 형태로 완전히 동일** 하고,  
오른쪽 아래 항만

- 순수 제약이면: $-\dot J v$
- Baumgarte 쓰면: $-(\dot J v + 2\alpha Jv + \beta^2 p)$

이렇게 바뀐 거예요.

특히 $\alpha=\beta=0$ 로 두면,

$$
b(q,v)=\dot J v
$$

이 되어, 바로 두 번째 논문 식과 완전히 일치합니다.

---

## 3\. 그래서 뭐가 “맞는가?”

요약하면:

- 두 식 모두 **동일한 constrained rigid-body dynamics** 를 표현
- 두 번째 식 = **holonomic 제약을 가속도 레벨에서 정확히 강제**  
	$\ddot p = 0 \Rightarrow J a + \dot J v = 0$
- 첫 번째 식 = 같은 제약에 **Baumgarte stabilization**  
	$\ddot p + 2\alpha\dot p + \beta^2 p = 0$ 를 써서,  
	수치오차로 인한 $p(q)$ 드리프트를 억제

즉,

> “어떤 논문은 이렇게, 어떤 논문은 저렇게 쓰는데 뭐가 맞아?”

👉 **둘 다 맞고, 둘 다 같은 원리에서 나온 것**  
다만 첫 번째는 수치적으로 더 안정하게 만들기 위해 $\alpha,\beta$ 를 넣은 버전,  
두 번째는 그 안정화항이 없는 “순수” KKT 버전이라고 이해하면 됩니다.

---

Baumgarte stabilization 이랑 penetration 이 가능한 contact 모델이랑 다른개념인거지?

---

응, **다른 개념** 이야. 겹치는 느낌은 조금 있지만 “무엇을 모델링하느냐”가 완전히 다르다고 보면 돼.

---

## 1\. Baumgarte stabilization이 하는 일

Baumgarte에서 시작점은

$$
p(q)=0
$$

같은 **rigid, 침투 불가(hard constraint)** 제약이야.  
그런데 수치적으로 적분하다 보면

- $p(q)\neq 0$ (발이 살짝 뜬 것처럼),
- 또는 $J(q)v = \dot p(q,v)\neq 0$

같은 **constraint drift** 가 생겨.

그래서 가속도 제약을

$$
\ddot p + 2\alpha \dot p + \beta^2 p = 0
$$

처럼 바꿔서,  
오차 $p,\dot p$ 가 생기면 “스프링+댐핑처럼” 다시 0으로 끌어오도록 **안정화** 만 해 주는 것뿐이야.

- 목적: **원래의 “침투 불가 제약”을 더 잘 유지** 하려고
- 역할: DAE의 제약을 수치적으로 안정하게 만드는 “수학적 트릭”

즉, *모델* 은 여전히 “rigid contact, penetration 안 된다고 가정”인데,  
수치오차 때문에 깨지지 않게 **제약 방정식을 수정** 한 거라고 보면 돼.

---

## 2\. Penetration이 가능한 contact 모델 (compliant / penalty contact)

여기서는 애초에

> “살짝 박혀도 된다, 대신 박힌 만큼 스프링처럼 힘을 준다”

라는 **접촉 물리 모델** 자체가 달라진 거야.

예:

- 바닥과 거리 $d(q)\le 0$ (음수면 penetration) 라고 두고,
- normal force를
	$$
	\lambda_n = k_p (-d)_+ + k_d (-\dot d)_+
	$$
	처럼 penetration 양에 비례하는 spring–damper로 둠.

즉,

- 목적: **접촉을 “부드러운 스프링”으로 모델링** 해서 penetration 자체가 물리적으로 허용됨
- penetration 깊이 = 스프링 변위 → 에너지 저장

여기서는 $p(q)=0$ 같은 hard equality가 아니라  
“ $p(q)$ 가 0 근처에 있긴 하지만, 실제로는 $-몇\text{mm}$ 정도 음수 될 수 있음” 을 의도적으로 허용하는 모델.

---

## 3\. 왜 헷갈리냐? (비슷해 보이는 이유)

Baumgarte 식을 다시 보면

$$
\ddot p + 2\alpha \dot p + \beta^2 p = 0
$$

이걸 mass–spring–damper 방정식으로 보면

$$
m \ddot p + c \dot p + k p = 0
$$

이랑 모양이 비슷해서 **“아, p를 스프링처럼 보고 있네?”** 라는 느낌이 들 수 있어.

하지만:

- Baumgarte:
	- $p(q)$ 는 **제약 오차(error)**
	- 이 오차가 0이 되도록 관성/가속도 측에서 “피드백 제어”를 하는 느낌
	- 기본 모델은 여전히 **rigid, no penetration** 을 목표로 함
- Penalty/Compliant contact:
	- $p(q)$ (또는 거리 $d$ )가 실제로 **변위** 이고, 거기에 실제 스프링 힘을 걸어줌
	- penetration이 **물리 상태** 의 일부가 됨

그래서 개념적으로:

> Baumgarte = “제약 방정식에 PD 컨트롤 걸어서 rigid 제약을 수치적으로 안정화”  
> Penalty contact = “아예 contact를 스프링–댐핑 물리 모델로 바꿔서 penetration 허용”

---

## 4\. 한 줄 요약

- **Baumgarte stabilization**
	- rigid contact / holonomic constraint를 위한 **constraint stabilization 기법**
	- penetration을 “모델링”하는 게 아니라, *침투 안 되게* 제약을 유지하려는 수치적 트릭
- **penetration 가능한 contact 모델 (penalty/compliant)**
	- contact 자체를 **부드러운 스프링으로 보는 물리 모델**
	- penetration이 실제 상태로 존재하고, 그만큼 힘이 생김

그래서,  
👉 **개념적으로 완전히 다른 것** 이 맞고,  
단지 수식 모양이 비슷해서 “스프링 같다”는 느낌만 공유하는 거라고 생각하면 돼.

---

여기서 틀린게 있는지 아주 꼼꼼히 확인해줘

---

좋아, 이 그림 내용 하나씩 다 뜯어서 볼게. 결론부터 말하면 **수학적으로 핵심 구조는 맞고**, 몇 군데 **기호/표현만 살짝 정리하면 완벽** 해질 것 같아.

---

## 1\. 기본 식

### (1) 상태–속도 관계

$$
\dot q = v
$$

✅ 완전히 정상. 여기서 $q\in\mathbb{R}^n$ , $v=\dot q\in\mathbb{R}^n$ .

---

### (2) 동역학 식

$$
M(q)\dot v + h(q,v) = S^\top \tau + J_c(q)^\top \lambda
$$

보통은

$$
M(q)\ddot q + h(q,\dot q) = S^\top\tau + J_c(q)^\top\lambda
$$

인데, 너가 $v=\dot q$ 를 이미 정의해둔 거라  
$\dot v = \ddot q$ 이라서 **같은 의미** 야.

- $M(q)\in\mathbb{R}^{n\times n}$
- $h(q,v) = C(q,v)v + \tau_g$ 정도로 정의하면 깔끔해.  
	(슬라이드에는 $C(q,v)\dot q$ 라고 썼는데, 이미 $v=\dot q$ 라서  
	그냥 $C(q,v)v$ 로 통일하는 게 좋음)
- $S\in\mathbb{R}^{m\times n}$ , $\tau\in\mathbb{R}^m$ 이면  
	$S^\top\tau\in\mathbb{R}^n$ → OK
- $J_c(q)\in\mathbb{R}^{n_\lambda\times n}$ , $\lambda\in\mathbb{R}^{n_\lambda}$ → $J_c^\top\lambda\in\mathbb{R}^n$ → OK

**컨셉 설명**

> “Contact force is not control variable.. it is external force (underactuated)”

물리적으로는 맞는 말이야. $\lambda$ 는 발에 작용하는 **반력/제약력** 이고 액추에이터로 직접 만드는 게 아니라,  
$\tau$ 와 제약식에서 **결과적으로 결정되는 값** 이니까.

단, OCP/MPC에서는 $\tau,\lambda$ 둘 다 “최적화 변수”로 두고 KKT 식으로 푸는 걸 많이 쓰니까  
*“물리적으로는 외력, 수학적으로는 최적화 변수로 다룬다”* 정도로만 기억하면 좋아.

---

## 2\. Holonomic contact 제약

$$
\Phi(q(T_i)) = 0
$$

where $\Phi$ is signed distance to ground

여기서 $\Phi(q)$ 는 각 접촉 프레임의 위치(또는 signed distance)를 모은 벡터로 이해하면 돼.

- 여러 발이 있으면 $\Phi:\mathbb{R}^n\to\mathbb{R}^{n_\lambda}$
- Jacobian:
	$$
	J(q) = \frac{\partial \Phi}{\partial q}(q) \in \mathbb{R}^{n_\lambda\times n}
	$$

다만 아래에서 $p(q)$ 라는 기호도 쓰고 있으니까  
**기호를 통일해서** $\Phi$ 대신 $p$ 만 쓰거나, 반대로 전부 $\Phi$ 로 쓰는 게 보기 좋음.

---

## 3\. KKT 시스템

너가 쓴 식:

$$
\begin{bmatrix}
M(q) & J(q)^\top \\
J(q) & 0
\end{bmatrix}
\begin{bmatrix}
\ddot q \\ -\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top u - h(q,v) \\
-b(q,v)
\end{bmatrix}
$$

이게 맞는지 한 줄씩 체크해볼게.

### (1) 동역학 + 제약식에서 유도

- 기본 동역학:
	$$
	M(q)\ddot q + h(q,v) = S^\top u + J(q)^\top\lambda
	$$
	(여기서 $u$ 를 $\tau$ 라고만 바꾸면 더 일관적이긴 함)
	정리하면:
	$$
	M(q)\ddot q - J(q)^\top\lambda = S^\top u - h(q,v)
	$$
- 가속도 레벨 제약(일반형):
	$$
	J(q)\ddot q + b(q,v) = 0 \quad \Rightarrow\quad J(q)\ddot q = -b(q,v)
	$$

이 둘을 KKT 형태로 쓰면

$$
\begin{bmatrix}
M & J^\top\\
J & 0
\end{bmatrix}
\begin{bmatrix}
\ddot q\\
-\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top u - h\\
-b
\end{bmatrix}
$$
- 첫 행: $M\ddot q + J^\top(-\lambda) = S^\top u - h$  
	⇔ $M\ddot q + h = S^\top u + J^\top\lambda$ ✅
- 둘째 행: $J\ddot q = -b$  
	⇔ $J\ddot q + b = 0$ ✅

👉 **부호, 크기, 차원 모두 일관적이고 맞음.**

단지 notation만 조금:

- 위에서는 $J_c$ 썼고 여기선 $J$ 썼으니 **같은 물건이면 기호 통일**.
- $u$ 대신 계속 $\tau$ 를 쓰면 “selection matrix $S$ ”랑 자연스럽게 맞아 떨어짐.

---

## 4\. b(q,v)b(q,v) 정의 & Baumgarte

네가 쓴 두 가지:

1. 그냥 rigid constraint일 때
	$$
	b(q,v) = \dot{J}(q,v)\,v
	$$
2. Baumgarte stabilization 쓸 때
	$$
	b(q,v) = \dot J(q,v) v + 2\alpha J(q)v + \beta^2 p(q)
	$$

이게 맞는지 다시 유도해보면:

- 위치 제약: $p(q)=0$
- 속도 제약: $\dot p = J(q)v = 0$
- 기본 가속도 제약:
	$$
	\ddot p = J\ddot q + \dot J v
	$$

### (a) Baumgarte 안 쓰는 경우

$$
\ddot p = 0 \Rightarrow J\ddot q + \dot J v = 0
$$

그래서

$$
b(q,v) = \dot J v
$$

놓고, 제약을 $J\ddot q + b = 0$ 로 쓰면 됨.  
→ **네 식과 일치.**

### (b) Baumgarte stabilization

Baumgarte는

$$
\ddot p + 2\alpha \dot p + \beta^2 p = 0
$$

즉

$$
J\ddot q + \dot J v + 2\alpha J v + \beta^2 p(q) = 0
$$

이므로

$$
b(q,v) = \dot J v + 2\alpha J v + \beta^2 p(q)
$$

으로 정의하고  
역시 $J\ddot q + b = 0$ 로 쓰면 됨.

👉 **Baumgarte 버전도 완전히 맞게 써졌어.**

---

## 5\. “틀린 부분” 정리 (수학적 오류는 없음, 다듬을 점만)

1. **기호 통일**
	- $J_c(q)$ vs $J(q)$ → 하나로 통일.
	- $u$ vs $\tau$ → 둘 중 하나로만 쓰기 (MPC에서는 보통 $u_k=\tau_k$ ).
	- $\Phi(q)$ vs $p(q)$ → contact position 함수 기호 하나로 통일.
2. **h(q,v) 표현**
	- 슬라이드 오른쪽 위:  
		`h(q,v) = C(q,v)\dot q + τ_g` 라고 써놨는데  
		이미 $\dot q=v$ 라서 `C(q,v)v + τ_g` 가 더 깔끔.
3. **설명 문장**
	- “Contact force is not control variable.. it is external force”  
		→ 문장 자체는 괜찮고, 혹시 엄밀히 쓰고 싶으면  
		“not directly actuated, but solved as Lagrange multiplier from constraints” 정도로 한 줄 더 달아주면 좋아.

그 외에 **KKT 블록, 오른쪽 항, $b(q,v)$ 정의, Baumgarte 항 모두 수학적으로 정확** 해.  
그래서 이 슬라이드 내용은 “동역학/접촉 모델 관점에서 틀린 건 없다”라고 봐도 돼.

---

S는 뭐야?

---

좋은 포인트 나왔다 😆  
여기서 $S$ 는 **“selection matrix (actuation matrix)”** 야.

---

## 1\. 왜 필요한지

동역학 식은

$$
M(q)\dot v + h(q,v) = S^\top \tau + J_c(q)^\top \lambda
$$

여기서

- $q \in SE(3)\times\mathbb{R}^N$  
	→ 6자유도 floating base + $N$ 개의 관절 각도  
	→ 전체 generalized 좌표 차원 $n = 6 + N$
- $\tau \in \mathbb{R}^N$  
	→ **모터가 걸어줄 수 있는 관절 토크** (보통 다리 관절들만)

하지만 동역학에서 **우변의 힘/토크 항은 $\mathbb{R}^n$** 차원을 가져야 해.  
(베이스 6자유도 + 관절 N자유도 전체에 대한 generalized force.)

그래서 $\tau$ 를 바로 넣을 수 없고,  
“관절 토크를 generalized force 벡터로 올려주는” 행렬이 필요함 → 그게 $S^\top$ .

---

## 2\. S 의 크기와 형태

- $n = 6+N$ (전체 generalized 좌표 수)
- $m = N$ (실제로 액추에이터가 있는 관절 수)
$$
S \in \mathbb{R}^{m \times n} = \mathbb{R}^{N \times (6+N)}
$$

floating base + 관절 순서로 $q = [q_{\text{base}},\ \theta]$ 를 잡으면,  
전형적인 $S$ 는

$$
S =
\begin{bmatrix}
0_{N \times 6} & I_{N}
\end{bmatrix}
$$

그래서

$$
S^\top \tau
=
\begin{bmatrix}
0_{6\times N}\\
I_N
\end{bmatrix}\tau
=
\begin{bmatrix}
0_{6}\\
\tau
\end{bmatrix}
$$

⇒ 베이스 6자유도에는 직접 토크를 못 걸고(0),  
관절 부분에는 $\tau$ 가 그대로 들어가는 generalized force가 됨.

---

## 3\. 예시: 4족 로봇

- floating base 6 DoF
- 각 다리에 3 DoF → 총 $N=12$ 관절

그러면

- $n = 6 + 12 = 18$
- $\tau \in \mathbb{R}^{12}$
- $S \in \mathbb{R}^{12 \times 18}$
- $S^\top\tau \in \mathbb{R}^{18}$ 이 전체 generalized force 벡터.

---

## 4\. 특수 케이스

- 만약 로봇이 **고정 베이스(manipulator)** 이고  
	모든 자유도가 액추에이터라면:
	- generalized 좌표 = joint angles만 → $n = N$
	- 이때는 그냥 $S = I_n$ 로 둬도 됨.  
		(그래서 많은 매니퓰레이터 책에서는 $S$ 를 아예 안 쓰고  
		$M(q)\ddot q + h(q,\dot q) = \tau + J^\top\lambda$ 이렇게 씀)

---

정리하면,

> **$S$** 는 “어떤 generalized 좌표에 모터가 달려 있는지를 골라서,  
> 그 관절 토크 $\tau$ 를 전체 generalized force 공간으로 임베딩해주는 선택 행렬” 이라고 이해하면 돼.

---

여기까진 알겠어.. 틀린게 있나? 그런데 왜 When the bodies of the system and environment collide, the generalized velocity of the system alters according to the equation of Newton's law of impact: $$ M(q) \\delta v-J^{\\mathrm{T}}(q) \\Lambda=0 $$ where $\\delta v \\in \\mathbb{R}^n$ denotes the impulsive change in the generalized velocity and $\\Lambda \\in \\mathbb{R}^{n\_\\lambda}$ denotes the stack of the impact forces. The evolution of the state between the impact is expressed as $$ \\left\[\\begin{array}{c} q^{+} \\\\ v^{+} \\end{array}\\right\]=\\left\[\\begin{array}{c} q^{-} \\\\ v^{-}+\\delta v \\end{array}\\right\], $$ 이렇게 되는거야

---

좋아, 여기까지 온 흐름은 아주 잘 잡고 있어 👍

## 1\. 네 파란 박스 식은 괜찮냐?

위쪽 박스 요약하면

- 접촉이 **이미 성립** 해서  
	$\Phi(q(t)) = 0$ (발이 땅에 붙어 있음)
- 속도-수준 제약
	$$
	\dot q = v
	$$
- 동역학 + 가속도-수준 제약을 묶어서
	$$
	\begin{bmatrix}
	M(q) & J(q)^\top\\
	J(q) & 0
	\end{bmatrix}
	\begin{bmatrix}
	\dot v \\ -\lambda
	\end{bmatrix}
	=
	\begin{bmatrix}
	S^\top\tau - h(q,v)\\
	-b(q,v)
	\end{bmatrix}
	$$
- 여기서  
	$b(q,v) = \dot J v$ (순수 가속도 제약)  
	또는  
	$b(q,v) = \dot J v + 2\alpha Jv + \beta^2 p(q)$ (Baumgarte)

이건 네가 인용한 논문 공식과 **완전히 같은 형태** 라서 OK야.  
부호도 맞고, $S$ 해석도 방금 얘기한 것처럼 actuation selection matrix 맞고.

아래 박스

- $\Phi(q(t)) \ge 0$ (발이 땅에 떨어져 있지 않거나 막 떨어지는 free-flight)
- 그냥
	$$
	\dot q = v,\qquad
	M(q)\dot v + h(q,v) = S^\top\tau
	$$

로 가는 것도 맞아.  
(엄밀히는 “>0”로 쓰고, “=0 이면서 normal velocity >0”일 때도 free-flight지만, 슬라이드 레벨에선 지금처럼 써도 무방.)

그래서 지금까지 정리한 continuous-time + Baumgarte 파트는 괜찮아.

---

## 2\. 왜 충돌에서 M(q) δv−J(q)⊤Λ=0M(q)\\,\\delta v - J(q)^\\top\\Lambda = 0 가 나오냐?

이제 **충돌 순간(impact)** 으로 가면 관점이 살짝 달라져:

- 충돌 시간 구간 $[t^-, t^+]$ 을 **매우 짧은** 구간이라고 보고,
- 그 짧은 동안 contact force가 엄청 크게 튀어서  
	“힘(force)” 보다는 “충격량(impulse)”가 유한하다고 보는 모델이야.

### 2.1 연속시간 동역학을 적분하기

기본 동역학은

$$
M(q)\dot v + h(q,v) = S^\top \tau + J(q)^\top\lambda.
$$

이걸 충돌 구간 $[t^-, t^+]$ 에 대해 적분하면

$$
\int_{t^-}^{t^+} M(q)\dot v\,dt
+
\int_{t^-}^{t^+} h(q,v)\,dt
=
\int_{t^-}^{t^+} S^\top \tau\,dt
+
\int_{t^-}^{t^+} J(q)^\top\lambda\,dt.
$$
- $\Delta t = t^+ - t^-$ 가 매우 작다고 보면,
	- $h,\,\tau$ 는 보통 유한한 크기 → 적분하면 $O(\Delta t)$ 라서 거의 0.
	- 반면 $\lambda$ 는 충돌 동안 엄청 크게 튀어서  
		적분값 $\displaystyle \Lambda = \int_{t^-}^{t^+}\lambda\,dt$ 는 유한한 값이 됨 (충격량).
- $q$ 는 이 짧은 시간 동안 **거의 움직이지 않는다** 고 가정 → $M(q)$ 와 $J(q)$ 를 상수로 봄.

그래서 좌변 첫 항:

$$
\int_{t^-}^{t^+} M(q)\dot v\,dt
\approx M(q)\int_{t^-}^{t^+}\dot v\,dt
= M(q)(v^+ - v^-)
= M(q)\delta v.
$$

우변은 큰 항만 남기면

$$
\int_{t^-}^{t^+} J(q)^\top\lambda\,dt
\approx J(q)^\top \Lambda.
$$

그 외 항들은 $\Delta t\to 0$ 에서 0으로 가니까 버림.

결과적으로

$$
M(q)\delta v = J(q)^\top\Lambda
\quad\Longleftrightarrow\quad
M(q)\delta v - J(q)^\top\Lambda = 0.
$$

여기서

- $\delta v = v^+ - v^- \in \mathbb{R}^n$ : 충돌로 인한 **속도 점프**,
- $\Lambda \in \mathbb{R}^{n_\lambda}$ : 접촉력의 **충격량(impulse)**.

이게 네가 적어준 **Newton’s law of impact** 를 generalized 좌표로 쓴 형태야.

### 2.2 상태 업데이트 식

충돌 동안 $q$ 는 거의 안 움직인다고 했으니

$$
q^+ \approx q^-.
$$

속도는 점프하니까

$$
v^+ = v^- + \delta v.
$$

그래서 상태 점프 맵이

$$
\begin{bmatrix} q^+ \\ v^+ \end{bmatrix}
=
\begin{bmatrix} q^- \\ v^- + \delta v \end{bmatrix}
$$

로 써지는 것.

(실제로는 이 $\delta v, \Lambda$ 에 대해 추가로  
impact 시점의 속도 제약 $J(q)v^+ = 0$ (no-slip, no-bounce) 같은 걸 같이 풀면,

$$
\begin{bmatrix}
M(q) & -J(q)^\top\\
J(q) & 0
\end{bmatrix}
\begin{bmatrix}
\delta v\\
\Lambda
\end{bmatrix}
=
\begin{bmatrix}
0\\
- J(q)v^-
\end{bmatrix}
$$

처럼 아까 acceleration KKT와 거의 같은 구조의 선형 시스템이 나와.)

---

### 2.3 요약

- **연속 접촉 구간**  
	→ 힘 $\lambda(t)$ 로 모델, Baumgarte 등으로 가속도 제약 enforced → 네 파란 박스 식.
- **충돌 순간**  
	→ 아주 짧은 시간에 힘이 크게 발생 → “힘” 대신 **충격량 $\Lambda$** 를 쓰고,  
	→ 동역학을 적분하면 $M(q)\delta v - J(q)^\top\Lambda = 0$ 가 됨.

그래서 slide 흐름은

1. free-flight ( $\Phi>0$ ): 일반 동역학
2. 접촉 모드 ( $\Phi=0$ ): KKT with $\lambda$
3. 모드 전환 순간: impact law with $\Lambda$

이렇게 3단계로 정리하면 딱 깔끔해질 거야.

---

왜 𝐽 ( 𝑞 ) 𝑣 + = 0이 J(q)v + =0 (no-slip, no-bounce)이고 왜 M(q)J(q)−J(q)⊤0\]\[δvΛ\]=\[0−J(q)v−\] 이식에는 코리올리 같은항들이 사라졌어?

---

좋은 포인트들만 골라서 물어본 거라서, 이 부분만 제대로 이해하면 contact-dynamics 거의 끝났다고 보면 돼 🙃

---

## 1\. 왜 J(q)v+=0J(q)v^+ = 0가 “no-slip, no-bounce” 조건인가?

- 접촉 패치의 holonomic constraint를
	$$
	p(q) = 0
	$$
	라고 두자. 여기서 $p(q)\in\mathbb{R}^{n_\lambda}$ 는 “발 위치(및 필요하면 회전)”가 **지면과의 상대 위치** 를 표현하는 함수야.
- 시간 미분을 하면
	$$
	\dot p(q,v) = J(q)v,
	$$
	여기서 $J(q) = \frac{\partial p}{\partial q}$ 는 contact Jacobian, $v=\dot q$ .

즉,

> $J(q)v$ = **접촉점의 속도(지면 기준)**

- 충돌 **직후** 속도를 $v^+$ 라고 하면,
	$$
	J(q)v^+ = 0
	$$
	는 “접촉점의 속도가 0이다”는 뜻이야.

속도를 normal / tangential 로 나누어 보면

$$
Jv^+ =
\begin{bmatrix}
v_\text{tan}^+\\[2pt]
v_\text{norm}^+
\end{bmatrix}
=0
$$
- $v_\text{norm}^+ = 0$ → 지면 방향으로 **튀어나가는(bounce)** 속도가 없음
- $v_\text{tan}^+ = 0$ → 지면을 **미끄러지지 않고 붙어서(sticking)** 있음

그래서 전체 $J(q)v^+=0$ 를 요구하는 건

> “충돌 이후에는 접촉점이 지면에 완전히 붙어서,  
> 정상 방향도, 접선 방향도 속도가 없다”

→ **no-slip + no-bounce** 모델이 되는 거야.

만약 *no-bounce만* 원하고, 접선은 미끄러지게 하고 싶으면 보통

- $J_n(q)v^+ = 0$ (normal Jacobian만)  
	이렇게만 두고, friction law는 별도의 inequality로 둔다.

---

## 2\. 왜 이 두 식이 합쳐져서

$$
\begin{bmatrix}
M(q) & -J(q)^\top\\[2pt]
J(q) & 0
\end{bmatrix}
\begin{bmatrix}
\delta v\\
\Lambda
\end{bmatrix}
=
\begin{bmatrix}
0\\
-\,J(q)v^-
\end{bmatrix}
$$

가 되나?

여기서

- $\delta v = v^+ - v^- \in \mathbb{R}^n$ : 충돌로 인한 속도 점프
- $\Lambda \in \mathbb{R}^{n_\lambda}$ : contact impulse (충격량)

### (1) Newton’s law of impact (충격량-운동량)

이전 답에서 봤듯이 짧은 충돌 구간을 적분하면

$$
M(q)\delta v = J(q)^\top \Lambda
\quad\text{(또는 부호 반대 convention도 있음)}
\tag{A}
$$

이건 “충격량이 운동량 변화를 만든다”는 **충격-운동량 식** 이야.

### (2) Impact 후 velocity constraint

앞에서 얘기한 no-slip, no-bounce:

$$
J(q)v^+ = 0.
$$

여기에 $v^+ = v^- + \delta v$ 를 대입하면

$$
J(q)(v^- + \delta v) = 0
\quad\Rightarrow\quad
J(q)\delta v = -J(q)v^-.
\tag{B}
$$

이제 (A), (B)를 하나의 블록 행렬로 쓰면

$$
\begin{bmatrix}
M & -J^\top\\[2pt]
J & 0
\end{bmatrix}
\begin{bmatrix}
\delta v\\
\Lambda
\end{bmatrix}
=
\begin{bmatrix}
0\\
-\,Jv^-
\end{bmatrix}
$$

이 나오는 거고, 여기서 $\delta v, \Lambda$ 를 동시에 푸는 거야.  
즉,

- 위 행: 충격-운동량 (dynamic equation)
- 아래 행: post-impact velocity contact constraint

가 합쳐진 형태라고 보면 된다.

---

## 3\. 왜 이 식에는 Coriolis, 중력 같은 h(q,v)h(q,v) 항이 사라졌어?

연속시간 dynamics는 원래

$$
M(q)\dot v + h(q,v) = S^\top \tau + J(q)^\top \lambda.
$$

이걸 충돌 구간 $[t^-, t^+]$ 에 대해 적분해 보자.

$$
\int_{t^-}^{t^+} M(q)\dot v\,dt
+
\int_{t^-}^{t^+} h(q,v)\,dt
=
\int_{t^-}^{t^+} S^\top\tau\,dt
+
\int_{t^-}^{t^+} J(q)^\top\lambda\,dt.
$$

여기서 **충돌 구간 길이** $\Delta t = t^+ - t^-$ 를 아주 작다고 보자.

1. $h(q,v)$
	- 중력, 코리올리, 센트리피털 등은 보통 “유한한 크기”의 힘이야.
	- 그런 힘을 $\Delta t$ 동안 적분하면 크기가 $O(\Delta t)$ .
	- $\Delta t \to 0$ 이면 → **0으로 수렴**.
2. $S^\top \tau$
	- 토크도 구동기가 낼 수 있는 힘은 유한하다 가정 → 마찬가지로 $O(\Delta t)$ → 0.
3. $\lambda$
	- contact force는 **충돌 순간** 에 “순간적으로 엄청 크게 튄다”고 모델링해.
	- 그래서 크기는 $O(1/\Delta t)$ 정도지만,  
		그걸 $\Delta t$ 동안 적분한 값
		$$
		\Lambda = \int_{t^-}^{t^+}\lambda\,dt
		$$
		은 유한한 값(충격량)으로 남는다고 보는 거야.
4. $M(q)\dot v$ 항은
	$$
	\int M(q)\dot v\,dt \approx M(q)\int \dot v\,dt
	= M(q)(v^+ - v^-) = M(q)\delta v.
	$$
	(충돌 동안 $q$ 가 거의 안 변한다고 보고 $M(q)$ 를 상수로 둔 근사)

그래서 $\Delta t \to 0$ 극한에서 남는 건

$$
M(q)\delta v = J(q)^\top \Lambda
$$

뿐이고, 나머지 $h(q,v)$ , $S^\top\tau$ 는 충돌 순간에 비하면 너무 작아서 무시되는 거야.

> 요약하면: **contact force/impulse만 “충격량 스케일”로 남고,  
> 나머지 힘들은 “시간이 너무 짧아서” 무시되는 모델** 이라서  
> impact 방정식에서는 $h(q,v)$ 가 안 나오는 것.

---

### 정리

- $J(q)v^+ = 0$  
	→ contact point가 지면에 **완전히 붙어 있는** 상태 → no-slip + no-bounce.
- 이 조건과 Newton impact law $M\delta v = J^\top\Lambda$ 를 합치면
	$$
	\begin{bmatrix}
	M & -J^\top\\
	J & 0
	\end{bmatrix}
	\begin{bmatrix}
	\delta v\\
	\Lambda
	\end{bmatrix}
	=
	\begin{bmatrix}
	0\\
	-Jv^-
	\end{bmatrix}
	$$
	가 자연스럽게 나온다.
- $h(q,v)$ , $S^\top\tau$ 가 안 보이는 이유는  
	**충돌 구간을 적분해서 충격량 스케일만 남겼기 때문** 이고,  
	그 항들은 $\Delta t$ 이 너무 작아서 0으로 사라진다.

이제 continuous contact KKT, Baumgarte, impact law까지 다 연결된 거라,  
슬라이드에 정리해두면 나중에 논문 쓸 때도 그대로 가져다 쓰기 좋을 거야 💪

---

그러면 다이나믹스가 세종류나 되는거야? (아주 엄밀하게 말해줘) 임펄스 contact swing?

---

좋은 질문이야. “다이나믹스가 세 종류냐?”를 **하이브리드 시스템 관점** 에서 아주 엄밀하게 정리해볼게.

---

## 0\. 기본은 하나의 연속시간 rigid-body 식

가장 근본적인 식은 항상 이거야

$$
M(q)\dot v + h(q,v) = S^\top\tau + J_c(q)^\top \lambda + f_\text{ext},
\quad \dot q = v.
$$
- $q\in\mathbb{R}^n, v=\dot q\in\mathbb{R}^n$
- $M,h,S$ 는 항상 같은 정의
- $J_c(q)$ , $\lambda$ 는 “현재 **어떤 발이 붙어 있냐** ”에 따라 달라짐  
	(contact set이 바뀌면 $J_c$ 행 개수, $\lambda$ 차원도 바뀜)

여기서 **contact 제약** 을 어떻게 모델링하느냐에 따라

- 연속적으로 흐르는 구간(flow)
- 순간적인 속도 점프(jump)

가 추가될 뿐이야.

---

## 1\. 연속 구간(flow dynamics): contact mode별 DAE

연속적으로 흐르는 동안은 두 가지 경우가 있어.  
하지만 “다른 식”이라기보다는, **같은 식의 서로 다른 모드** 라고 보는 게 맞아.

### (1) Swing / Flight 모드 (발이 떨어져 있을 때)

발이 지면에 안 닿아 있으면, holonomic contact 제약이 없음 → $J_c = 0, \lambda = 0$ .

$$
\dot q = v,
\qquad
M(q)\dot v + h(q,v) = S^\top\tau.
$$

이게 흔히 말하는 “스윙 다이나믹스 / 비접촉 다이나믹스”.

### (2) Stance / Continuous contact 모드 (발이 붙어 있을 때)

특정 contact set $C$ 가 활성화되어 있다고 하자.

- holonomic 위치 제약
	$$
	p(q) = 0 \quad(\text{또는 } \Phi(q)=0)
	$$
- 속도 제약
	$$
	J_c(q)v = 0
	$$
- (원하면 Baumgarte로 가속도 레벨 제약)
	$$
	J_c(q)\dot v + \dot J_c(q,v)v + 2\alpha J_c(q)v + \beta^2 p(q) = 0
	$$

이걸 $M\dot v + h = S^\top\tau + J_c^\top\lambda$ 와 합치면 **연속시간 DAE** 또는 그에 상응하는 KKT 시스템이 나와:

$$
\begin{bmatrix}
M(q) & J_c(q)^\top\\
J_c(q) & 0
\end{bmatrix}
\begin{bmatrix}
\dot v\\
-\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top\tau - h(q,v)\\
-b(q,v)
\end{bmatrix},
$$

여기서  
$b(q,v)=\dot J v$ (순수 가속도 제약)  
또는 $b(q,v)=\dot J v + 2\alpha Jv + \beta^2 p(q)$ (Baumgarte).

> **정리:**  
> 연속 구간에서는
> 
> - contact 없는 모드(swing): $\lambda=0, J_c=0$
> - contact 있는 모드(stance): $\lambda$ 를 풀어서 DAE/KKT로 계산  
> 	이 두 가지 “모드”가 있을 뿐이고, 기본 식은 같다.

그래서 “스윙 다이나믹스 vs 컨택 다이나믹스”는  
**연속시간 flow를 위한 서로 다른 contact 모드** 라고 보면 엄밀하다.

---

## 2\. 충돌 순간(jump dynamics): impulsive contact

발이 지면에 “닿는 순간”은 시간적으로 **매우 짧은 구간** 이고, 거기서만 contact force가 극단적으로 커지면서 **충격량(impulse)** 를 만든다고 가정해.

이때는 보통 이렇게 모델링해:

- 속도 점프: $v^+ = v^- + \delta v$
- 위치는 연속: $q^+ = q^-$
- Newton impact law
	$$
	M(q)\,\delta v = J_c(q)^\top \Lambda
	$$
- post-impact no-slip, no-bounce
	$$
	J_c(q)v^+ = 0 \quad\Rightarrow\quad J_c(q)\delta v = -J_c(q)v^-.
	$$

두 식을 합친 KKT가

$$
\begin{bmatrix}
M & -J_c^\top\\
J_c & 0
\end{bmatrix}
\begin{bmatrix}
\delta v\\
\Lambda
\end{bmatrix}
=
\begin{bmatrix}
0\\
- J_c v^-
\end{bmatrix}.
$$

여기에는 **Coriolis/중력/토크 항이 안 나오는 이유** 는,  
아까 설명했듯이 $\Delta t\to 0$ 인 극단적으로 짧은 시간 동안 적분하면  
그 항들의 기여는 $O(\Delta t)$ 로 사라지고,  
contact force만 $O(1)$ 짜리 impulse로 남기 때문이야.

> **정리:** 이건 ODE가 아니라,  
> “상태 점프를 정의하는 이산 이벤트(impact map)” 이다.

---

## 3\. 그래서 “세 종류의 다이나믹스냐?”에 대한 엄밀한 답

엄밀하게 말하면 **“세 종류의 식”이 있긴 하지만, 각자의 역할이 다르다** 라고 말하는 게 제일 정확해.

1. **연속 flow (swing 모드)**
	$$
	\dot q = v,\quad M(q)\dot v + h(q,v) = S^\top\tau.
	$$
2. **연속 flow (stance 모드, contact 활성)**
	$$
	\begin{cases}
	\dot q = v,\\
	M(q)\dot v + h(q,v) = S^\top\tau + J_c(q)^\top\lambda,\\
	p(q)=0,\; J_c(q)v=0 \text{ (또는 Baumgarte 가속도 제약)}.
	\end{cases}
	$$
	→ KKT/DAE 형태로 풀어서 $\dot v,\lambda$ 얻음.
3. **이산 jump (impact 순간)**
	$$
	q^+ = q^-,\quad
	\begin{bmatrix}
	M & -J_c^\top\\
	J_c & 0
	\end{bmatrix}
	\begin{bmatrix}
	\delta v\\
	\Lambda
	\end{bmatrix}
	=
	\begin{bmatrix}
	0\\
	- J_c v^-
	\end{bmatrix},
	\quad v^+ = v^- + \delta v.
	$$

하이브리드 시스템 용어로 쓰면

- **mode / domain**: contact set에 따라 달라지는 연속 DAE (1), (2)
- **guard / reset map**: touchdown 이벤트에서 (3)이 적용됨
- liftoff는 “ $\lambda$ 가 0이 되고 contact set에서 그 발을 빼는 모드 전환”만 있고, 속도 점프는 없음 (continuous transition).

그래서 네가 말한

> “임펄스 / contact / swing 다이나믹스?”

를 좀 더 엄밀하게 말하면:

- swing & continuous contact 는 **서로 다른 contact 모드를 갖는 하나의 연속시간 dynamics family**
- impulse 는 **그 모드 사이를 잇는 이산 jump map**

이라고 정리하는 게 가장 정확하다 👍

---

stance에서 swiing할떄는 임펄스는 없어? smooth 야?

---

좋은 포인트야. 한 줄로 말하면:

> **스탠스 → 스윙(liftoff) 전환에는 보통 *임펄스가 없고*, $q,v$ 는 연속(smooth)하게 이어진다고 가정한다.**  
> (가속도 $\dot v$ 는 뚝 끊겨도 됨)

조금 더 엄밀하게 정리해볼게.

---

## 1\. 터치다운 vs 리프트오프의 차이

### 터치다운(touchdown: swing → stance)

터치다운 직전에는

- 발이 공중에 있으니까 contact 제약이 없음  
	$\Rightarrow J_c(q) v^- \neq 0$ (보통 지면에 상대속도가 있음)

터치다운 직후에는 “no-slip, no-bounce”를 강제로 만족시키고 싶어서

$$
J_c(q) v^+ = 0
$$

를 요구하지?  
그러면 $v^- \to v^+$ 로 속도가 바뀌어야 하고, 그걸 만드는 게 바로 **임펄스 $\Lambda$**:

$$
M(q)\,(v^+ - v^-) = J_c(q)^\top \Lambda
$$

여기서는 $\Lambda$ 가 $O(1)$ 크기인 충격량이고,  
다른 힘/토크/코리올리는 $\Delta t\to 0$ 에서 무시되기 때문에 KKT 식에 안 들어가는 거야.

→ **터치다운은 속도 점프가 필요하니까 “임펄스 다이나믹스(jump)”가 들어간다.**

---

### 리프트오프(liftoff: stance → swing)

리프트오프 전에는

- 발이 지면에 붙어서
	$$
	p(q)=0,\quad J_c(q) v^- = 0
	$$
- normal force $\lambda_n > 0$ (지면이 발을 미는 중)

리프트오프 순간에 우리가 하는 일은

1. **contact 제약을 더 이상 강제하지 않고**  
	그 발을 active set $C$ 에서 빼버림 (즉, $J_c, \lambda$ 에서 해당 행 제거)
2. $\lambda$ 도 0 으로 떨어짐 (normal force가 사라짐)

이때 post-event 상태를

$$
q^+ = q^-,\quad v^+ = v^-
$$

로 그대로 가져가도 아무 문제가 없어.  
왜냐면 스윙 모드에서는

- $p(q)=0$ 도, $J_c(q) v=0$ 도 **더 이상 요구하지 않기 때문** 이야.

즉, **추가로 바꿔야 하는 속도 조건이 없으니까 임펄스가 필요 없다.**

다만, 연속 다이나믹스는 이렇게 바뀐다:

- 리프트오프 직전(stance 모드)
$$
M(q)\dot v^- + h(q,v) = S^\top \tau + J_c(q)^\top\lambda
$$
- 리프트오프 직후(swing 모드)
$$
M(q)\dot v^+ + h(q,v) = S^\top \tau
$$

여기서 $\dot v^-$ 와 $\dot v^+$ 는 일반적으로 **다를 수 있어**.  
즉,

- $q(t)$ , $v(t)$ 는 연속(C¹)
- $\dot v(t)$ 는 불연속(C⁰)

이 되는 전형적인 모드 전환이야.

---

## 2\. “다이나믹스가 세 종류냐?” 다시 요약

하이브리드 관점에서 보면:

1. **연속모드 A: swing / flight**
	$$
	\dot q = v,\quad M(q)\dot v + h(q,v) = S^\top \tau
	$$
2. **연속모드 B: stance (holonomic contact 활성)**
	$$
	\begin{cases}
	\dot q = v,\\[2pt]
	M(q)\dot v + h(q,v) = S^\top \tau + J_c(q)^\top\lambda,\\
	p(q)=0,\;J_c(q)v=0 \text{ (또는 Baumgarte 가속도 제약)}
	\end{cases}
	$$
3. **점프 이벤트: touchdown**
	$$
	q^+ = q^-,\quad
	\begin{bmatrix}
	M & -J_c^\top\\
	J_c & 0
	\end{bmatrix}
	\begin{bmatrix}
	\delta v\\
	\Lambda
	\end{bmatrix}
	=
	\begin{bmatrix}
	0\\
	- J_c v^-
	\end{bmatrix},\quad
	v^+ = v^- + \delta v.
	$$
- **stance → swing (liftoff)**  
	→ 모드 B 에서 모드 A로만 바꾸고,
	$$
	q^+ = q^-,\quad v^+ = v^-
	$$
	로 두는 **continuous transition** (임펄스 없음).
- **swing → stance (touchdown)**  
	→ 위의 KKT로 속도 점프와 임펄스 계산하는 **discrete jump**.

그래서 네 질문에 딱 맞게 말하면:

> 🔹 **stance → swing 전환에는, 보통 rigid no-slip 모델에서는 임펄스가 없고, $q,v$ 는 smooth(연속)하게 이어진다.**  
> 단지 contact force가 0이 되면서 가속도 $\dot v$ 가 뚝 바뀔 뿐이다.

---

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %2345678901234567890123456789012345678901234567890123456789012345678901234567890 % 1 2 3 4 5 6 7 8 \\documentclass\[letterpaper, 10 pt, conference\]{ieeeconf} % Comment this line out % if you need a4paper % \\documentclass\[a4paper, 10pt, conference\]{ieeeconf} % Use this line for a4 % paper \\IEEEoverridecommandlockouts % This command is only % needed if you want to % use the \\thanks command \\overrideIEEEmargins % See the \\addtolength command later in the file to balance the column lengths % on the last page of the document \\usepackage\[utf8\]{inputenc} \\usepackage\[T1\]{fontenc} \\usepackage{amsmath} \\usepackage{mathrsfs} \\usepackage{amsfonts} \\usepackage{algorithm} \\usepackage{algorithmicx} \\usepackage{algpseudocode} \\usepackage{color} \\usepackage{hyperref} \\renewcommand{\\algorithmicrequire}{\\textbf{Input:}} \\renewcommand{\\algorithmicensure}{\\textbf{Output:}} \\usepackage{graphicx} \\usepackage{here} \\usepackage{wrapfig} % The following packages can be found on http:\\\\www.ctan.org %\\usepackage{graphics} % for pdf, bitmapped graphics files %\\usepackage{epsfig} % for postscript graphics files %\\usepackage{mathptmx} % assumes new font selection scheme installed %\\usepackage{mathptmx} % assumes new font selection scheme installed %\\usepackage{amsmath} % assumes amsmath package installed %\\usepackage{amssymb} % assumes amsmath package installed \\title{\\LARGE \\bf Whole-body model predictive control with rigid contacts \\\\ via online switching time optimization } \\author{Sotaro Katayama$^{1}$ and Toshiyuki Ohtsuka$^{1}$% <-this % stops a space % \\thanks{\*This work was not supported by any organization}% <-this % stops a space \\thanks{$^{1}$S. Katayama and T. Ohtsuka are with the Department of System Science, Graduate School of Informatics, Kyoto University, Kyoto, Japan {\\tt\\small katayama@sys.i.kyoto-u.ac.jp}, {\\tt\\small ohtsuka@i.kyoto-u.ac.jp}}% } \\begin{document} \\onecolumn \\noindent © 2022 IEEE. Personal use of this material is permitted. Permission from IEEE must be obtained for all other uses, in any current or future media, including reprinting/republishing this material for advertising or promotional purposes, creating new collective works, for resale or redistribution to servers or lists, or reuse of any copyrighted component of this work in other works. \\hspace{1cm} \\noindent \\textbf{Published article:} \\\\ \\noindent S. Katayama and T. Ohtsuka, \` `Whole-body model predictive control with rigid contacts via online switching time optimization,'' 2022 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS2022), 2022, pp. 8858--8865. `\\twocolumn \\maketitle \\thispagestyle{empty} \\pagestyle{empty} %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\begin{abstract} This study presents a whole-body model predictive control (MPC) of robotic systems with rigid contacts, under a given contact sequence using online switching time optimization (STO). We treat robot dynamics with rigid contacts as a switched system and formulate an optimal control problem of switched systems to implement the MPC. We utilize an efficient solution algorithm for the MPC problem that optimizes the switching times and trajectory simultaneously. The present efficient algorithm, unlike inefficient existing methods, enables online optimization as well as switching times. The proposed MPC with online STO is compared over the conventional MPC with fixed switching times, through numerical simulations of dynamic jumping motions of a quadruped robot. In the simulation comparison, the proposed MPC successfully controls the dynamic jumping motions in twice as many cases as the conventional MPC, which indicates that the proposed method extends the ability of the whole-body MPC. We further conduct hardware experiments on the quadrupedal robot Unitree A1 and prove that the proposed method achieves dynamic motions on the real robot. \\end{abstract} %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\section{Introduction} A fundamental difficulty in controlling robotic systems lies in discrete events involved in their dynamics. Essential tasks of robots such as manipulation and locomotion involve contacts with the environment. Making and breaking contacts result in switches of their dynamics and impulsive changes in their state. Therefore, robot systems are inherently modeled as hybrid dynamical systems. Furthermore, some classes of robots such as quadrupedal robots and humanoid robots are underactuated. Owing to these difficulties, most analytical model-based controllers focus on only particular classes of problems. For example, the hybrid zero dynamics controller is a successful approach focusing on bipedal locomotion \\cite{bib:hybridZeroDynamicsPlanar, bib:hybridZeroDynamicsCassie}. However, once we consider more complicated cases: acrobatic jumping, walking on uneven terrain, and multi-contact situations in the real world, such analytical construction of controllers are still difficult. % \\begin{figure}\[ht\] \\begin{figure} \\centering % \\includegraphics\[scale=0.1\]{snapshots\_a1.png} % \\includegraphics\[scale=0.12\]{a1.pdf} % \\includegraphics\[scale=0.13\]{a1.pdf} % % \\vspace{7mm} \\includegraphics\[scale=0.32\]{conceptual\_color.pdf} \\caption{ % Upper: quadrupedal robot Unitree A1 that is utilized in the numerical and hardware experiments of this study. Lower: conceptual diagram of comparison between (left) the conventional model predictive control (MPC) with fixed switching times and (right) the proposed MPC with online switching time optimization. % The proposed MPC optimizes the switching times $t\_1, t\_2$ and trajectory $x$ simultaneously, while the conventional MPC solely optimizes the trajectory under the fixed switching times. Conceptual diagram of comparison between (left) the conventional model predictive control (MPC) with fixed switching times and (right) the proposed MPC with online switching time optimization. The proposed MPC optimizes the switching times $t\_1, t\_2$ and trajectory $x$ simultaneously, while the conventional MPC solely optimizes the trajectory under the fixed switching times. } \\label{fig:a1} \\end{figure} Model predictive control (MPC), which solves trajectory optimization problems online, is expected to be a unified model-based approach to control the robotic systems with contacts; hence, if we can solve the MPC problem for the hybrid systems online, we can realize the robot control systems considering the future discrete event (e.g., interactions with the environment). However, the hybrid MPC problem is generally formulated as a mixed-integer nonlinear program (MINLP), which is an NP-hard problem owing to its combinatorial nature \\cite{bib:MINLP}. A remarkable approach that can avoid the combinatorial nature is the contact-implicit trajectory optimization (CITO), which is often formulated as mathematical programs with complementarity constraints (MPCC) \\cite{bib:MPCC2} or bi-level optimization problems \\cite{bib:MPCC1, bib:implicitHardContact}. However, MPCC inherently lacks constraint qualifications such as the linear independence constraint qualification (LICQ), and this leads to numerical ill-conditioning. In addition, numerical alleviations for the LICQ problem often cause undesirable stationary points \\cite{bib:MPCCLimits}; thus, it is difficult to even solve MPCC off-line. Bi-level optimization is also difficult to solve in general, for example, even a linear bi-level optimization problem is NP-hard \\cite{bib:bilevelNPhard}. There are other heuristic approximation methods toward CITO \\cite{bib:springDamperCITO, bib:mujoco}, which can be seen as kinds of soft contact models. However, once the problem involves rigid contacts, these approximation methods can cause non-physical artifacts \\cite{bib:validatingSimulators} or their convergence performance can be significantly decreased. Another tractable and still practical approach is to fix the contact sequence. In practical situations, a robot has a high-level planner that computes the feasible contact sequence, considering information from perception systems (e.g., safe regions in terrain for foot placements) \\cite{bib:PlannningTerrainMapping}. A low-level motion planner or the MPC controller then optimizes the trajectory, based on the contact sequence. In this case, the low-level optimization problem is defined, to determine the trajectory and instants of each discrete event (making or breaking the contacts). The optimization problem to determine the instants of discrete events is particularly known as the switching time optimization (STO) problem. However, it has been difficult to solve the optimal control problem (OCP) involving the STO problem efficiently \\cite{bib:twoStage, bib:twoStageConstrained}. Accordingly, the application of the STO approach remains the offline trajectory optimization of simplified robot models \\cite{bib:twoStageApplication1, bib:twoStageApplication2}. Therefore, recent successful applications of MPC to robotic systems have still been limited to the case with the fixed switching instants \\cite{bib:MPCRobot1}. However, in practical situations, the behavior of the robot can be different from the predicted one, and the pre-computed switching instants can become infeasible or unreasonable during control, due to model mismatches, disturbances, and dynamic changes in the environment that are not predicted in advance. In such cases, the control performance deteriorates or the MPC optimizer fails to converge to a feasible solution. It is worth noting that there are heuristics to adapt the contact timings online \\cite{bib:switchingTimeHeuristic1, bib:switchingTimeHeuristic2}. However, such heuristics can lack versatility; the resultant motions can be conservative and cannot treat multi-objective cost and constraints (for example, \\cite{bib:switchingTimeHeuristic1} does not consider the friction cone constraints). Moreover, the MPC optimizer can still fail to determine a feasible solution with the heuristic timings. \\subsection{Contribution and paper outline} In this study, we propose a whole-body MPC of robots with rigid contacts using the online STO. Fig. \\ref{fig:a1} illustrates the conceptual diagram of the comparison between the existing MPC framework and proposed MPC. We utilize an efficient Newton-type algorithm for the OCPs involving STO problems proposed in our previous study \\cite{bib:STORiccati}. The algorithm enables us to efficiently optimize the trajectory and switching times simultaneously. However, the applicability of the method of \\cite{bib:STORiccati} for MPC is not discussed in the previous study, it only demonstrates offline trajectory optimization problems involving the STO problem. This study implements MPC utilizing the STO algorithm, and proposes several ways to improve the numerical robustness of the MPC, e.g., heuristic regularization and minimum dwell-time constraints. We conducted numerical simulations on dynamic jumping of a quadrupedal robot and demonstrated that the proposed whole-body MPC with online STO successfully controls the dynamic motions, while conventional MPC with fixed switching times cannot find a feasible solution, thereby failing in the control. This advantage is observed in various simulation settings, which demonstrates that the proposed method extends the ability of MPC for robots with rigid contacts. % We further conducted hardware experiments of our MPC with online STO on quadruped robot Unitree A1, and demonstrated that the proposed MPC with online STO achieved dynamic control of a real robotic system that involves disturbances and model mismatches. We further conducted hardware experiments of our MPC with online STO on quadruped robot Unitree A1 \\cite{bib:a1}, and demonstrated that the proposed MPC with online STO achieved dynamic control of a real robotic system that involves disturbances and model mismatches. The contributions of this study are then summarized as follows: \\begin{itemize} \\item To the best of our knowledge, this is the first study that realizes the whole-body MPC of robots with rigid contacts using the online STO. \\item We conducted simulation studies on dynamic jumping control of a quadrupedal robot, and demonstrated that the proposed whole-body MPC with the online STO extends the ability of MPC for robots with rigid contacts. \\item We conducted hardware experiments of our MPC with online STO on quadruped robot Unitree A1. \\end{itemize} The remainder of this paper is organized as follows: Section \\ref{section:formulation} models the robot dynamics with rigid contacts as a switched system and formulates its OCP. Section \\ref{section:mpc} describes the MPC with online STO for the OCP described in Section \\ref{section:formulation}. Section \\ref{section:simulation} demonstrates the effectiveness of the proposed MPC with online STO over the conventional MPC with fixed switching times, through numerical simulation of the whole-body control of a quadruped robot jumping. Section \\ref{section:experiments} conducts hardware experiments on the quadrupedal robot Unitree A1 and demonstrates that the proposed method achieves dynamic motions on the real robot. Finally, a brief summary and mention of future studies are presented in Section \\ref{section:conclu}. \\section{Optimal Control Problem Formulation}\\label{section:formulation} \\subsection{Rigid body systems with rigid contacts} First, we model a rigid body system with rigid contacts (a robot having contacts with the environment) as a switched system, and formulate its OCP, as \\cite{bib:DDPContact, bib:crocoddyl, bib:twoStageApplication2}. To formulate an OCP of the switched systems without the combinatorial nature or complementarity constraints, we assume that the contact sequence (the sequence of the active contacts) is given, for example, it is provided by a higher-level planner. Let $q, v, a \\in \\mathbb{R}^n$, $\\lambda \\in \\mathbb{R}^{n\_{\\lambda}}$, and $u \\in \\mathbb{R}^{m}$ be the configuration, generalized velocity, acceleration, stack of the contact forces, and joint torques, respectively. Note that the presented formulation can consider the configuration space including $SE(3)$ to model the floating base as \\cite{bib:liftedContactDynamics}, while this study assumes the Euclidian configuration space for notational simplicity. Also note that the contact dimension $n\_{\\lambda}$ alters depending on combinations of the active contacts. The equation of motion of the rigid-body system is then expressed as: \\begin{equation}\\label{eq:equationOfMotion} M(q) a + h(q, v) - J^{\\rm T} (q) \\lambda = S^{\\rm T} u, \\end{equation} where $M (q) \\in \\mathbb{R}^{n \\times n}$ denotes the inertia matrix, $h (q, v) \\allowbreak \\in \\mathbb{R}^{n}$ encompasses the Coriolis, centrifugal, and gravitational terms, $J (q) \\in \\mathbb{R}^{n\_{\\lambda} \\times n}$ denotes the stack of the contact Jacobians, and $S \\in \\mathbb{R}^{m \\times n}$ denotes the selection matrix. We assume that $J(q)$ is non-singular throughout this paper. Because the contact sequence is provided, we can treat the contact constraints as a bilateral constraint of the form \\begin{equation}\\label{eq:p} {\\bf p} (q) = 0, \\end{equation} where ${\\bf p} (q) \\in \\mathbb{R}^{n\_{\\lambda}}$ is the stack of the positions (and includes rotations for surface contacts) of the active contact frames. Furthermore, instead of considering (\\ref{eq:p}) over a time interval, we consider the constraint on the frame acceleration the over the time interval \\cite{bib:baumgarte}: \\begin{subequations}\\label{subeq:baum} \\begin{equation}\\label{eq:a} {\\bf a} (q, v, a):= \\ddot{\\bf p} + 2 \\alpha \\dot{\\bf p} + \\beta ^2 {\\bf p} = J (q) a + {\\bf b} (q, v), \\end{equation} where $\\alpha$ and $\\beta$ are weight parameters, and we define \\begin{equation}\\label{eq:b} {\\bf b} (q, v):= \\dot{J} (q, v) v + 2 \\alpha J (q) v + \\beta^2 {\\bf p} (q). \\end{equation} \\end{subequations} Then the original position constraint (\\ref{eq:p}) is satisfied over the time interval provided that (\\ref{eq:p}) and the equality constraint on the contact velocity, \\begin{equation}\\label{eq:v} \\dot{\\bf p} (q, v) = J(q) v = 0, \\end{equation} are satisfied at some points in the interval \\cite{bib:baumgarteParameters}. Equation (\\ref{subeq:baum}) is reduced to twice the time derivative of (\\ref{eq:p}) with $\\alpha = \\beta = 0$; however, the constraint violation of the original position constraint (\\ref{eq:p}) can be accumulated because of the numerical computation. $\\alpha = \\beta > 0$ is typically chosen to stabilize the violation of the original constraint (\\ref{eq:p}). By combining (\\ref{eq:equationOfMotion}) and (\\ref{subeq:baum}), we obtain the contact-consistent forward dynamics: \\begin{equation}\\label{eq:contactDynamics} \\begin{bmatrix} a \\\\ - \\lambda \\end{bmatrix} = \\begin{bmatrix} M (q) & J^{\\rm T} (q) \\\\ J (q) & O \\end{bmatrix}^{-1} \\begin{bmatrix} S ^{\\rm T} u - h (q, v) \\\\ - {\\bf b} (q, v) \\end{bmatrix}. \\end{equation} We define the state vector and state equation as \\begin{equation}\\label{eq:stateEquation} % \\begin{equation} x:= \\begin{bmatrix} q \\\\ v \\end{bmatrix}, % \\end{equation} % and we have a state equation in the form of % \\begin{equation}\\label{eq:stateEquation} \\;\\;\\; \\dot{x} = f (x, u):= \\begin{bmatrix} v \\\\ a (x, u) \\end{bmatrix}, \\end{equation} respectively, where $a (x, u) \\in \\mathbb{R}^n$ is a function of $x$ and $u$ as defined in (\\ref{eq:contactDynamics}). We would like to emphasize that the state equation (\\ref{eq:stateEquation}) switches depending on the combination of active contacts, which we also refer to \` `contact mode'' in the following.  `That is, the rigid body system with contacts is a switched system. We express the state equations (\\ref{eq:stateEquation}) for each contact mode as \\begin{equation\*}\\label{eq:stateEquationSwitch} \\dot{x} = f\_{k} (x, u), \\end{equation\*} where $k$ denotes the index of the contact mode. We refer to $k$ as the index of an active subsystem of the switched system in the following. When the bodies of the system and environment collide, the generalized velocity of the system alters according to the equation of Newton's law of impact: \\begin{equation}\\label{eq:equationOfImpulse} M (q) \\delta v - J ^{\\rm T} (q) \\Lambda = 0, \\end{equation} where $\\delta v \\in \\mathbb{R}^n$ denotes the impulsive change in the generalized velocity and $\\Lambda \\in \\mathbb{R}^{n\_{\\lambda}}$ denotes the stack of the impact forces. The evolution of the state between the impact is expressed as \\begin{equation}\\label{eq:qvEvolutionImpulse} \\begin{bmatrix} q^+ \\\\ v^+ \\end{bmatrix} = \\begin{bmatrix} q^- \\\\ v^- + \\delta v \\end{bmatrix}, \\end{equation} where $q^-, v^- \\in \\mathbb{R}^n$ denote the configuration and velocity immediately before the impulse and $q^+, v^+ \\in \\mathbb{R}^n$ do immediately after the impulse, respectively. The contact position constraint (\\ref{eq:p}) for the frames with the impact is also imposed at the impulse instant, which corresponds to switching or guard conditions of the hybrid systems \\cite{bib:hybridZeroDynamicsPlanar, bib:hybridZeroDynamicsCassie}. We assume a completely inelastic collision, in that the contact velocity constraints (\\ref{eq:v}) holds for the velocity immediately after the impulse $v^+ = v^- + \\delta v$, i.e., \\begin{equation}\\label{eq:vplus} {\\bf v} (q^-, v^-, \\delta v):= \\dot{\\bf p} (q^-, v^- + \\delta v) = J (q^-) (v^- + \\delta v) = 0. \\end{equation} By combining (\\ref{eq:equationOfImpulse}) and (\\ref{eq:vplus}), we obtain the impulse dynamics: \\begin{equation}\\label{eq:impulseDynamics} \\begin{bmatrix} \\delta v \\\\ - \\Lambda \\end{bmatrix} = \\begin{bmatrix} M (q^-) & J^{\\rm T} (q^-) \\\\ J (q^-) & O \\end{bmatrix}^{-1} \\begin{bmatrix} 0 \\\\ - J (q^-) v^- \\end{bmatrix}. \\end{equation} With these settings, the state jump equation is expressed as \\begin{equation}\\label{eq:jumpEquation} x ^+:= \\begin{bmatrix} q ^+ \\\\ v ^+ \\end{bmatrix} = \\psi (x^-) = \\begin{bmatrix} q^- \\\\ v ^- + \\delta v ^- (x^-) \\end{bmatrix}, \\end{equation} where $\\delta v^- (x^-) \\in \\mathbb{R}^n$ is a function of $x^-$, as defined in (\\ref{eq:impulseDynamics}). Note that the impulse forces occur only for bodies that have impacts with the environment. Therefore, (\\ref{eq:p}) and (\\ref{eq:jumpEquation}) change depending on the contact modes immediately before and after the collision ($k-1$ and $k$), which are expressed as \\begin{equation\*}\\label{eq:switchingConditionSwitch} {\\rm \\bf p}\_{k-1, k} (x^-) = 0 \\end{equation\*} and \\begin{equation\*}\\label{eq:jumpEquationSwitch} x ^+ = \\psi\_{k-1, k} (x^-), \\end{equation\*} respectively. \\subsection{Inequality constraints} The robot system involves several physical limitations, such as joint position, velocity, and torque limits. Furthermore, contact force must lie inside the friction cone; otherwise, the resultant solution can be physically-infeasible (for example, the solution allows negative-direction normal contact forces). We thus introduce polyhedral-approximated friction cone constraint for each contact force $\[\\lambda\_x \\;\\, \\lambda\_y \\;\\, \\lambda\_z\]$ that is expressed in the contact surface frame as: \\begin{equation}\\label{eq:frictionCone} \\begin{bmatrix} \\lambda\_x + \\frac{\\mu}{\\sqrt{2}} \\lambda\_z\\\\ - \\lambda\_x + \\frac{\\mu}{\\sqrt{2}} \\lambda\_z\\\\ \\lambda\_y + \\frac{\\mu}{\\sqrt{2}} \\lambda\_z \\\\ - \\lambda\_y + \\frac{\\mu}{\\sqrt{2}} \\lambda\_z \\\\ \\lambda\_z \\end{bmatrix} \\geq 0, \\end{equation} where $\\mu > 0$ is the friction coefficient. Note that the friction cone constraint (\\ref{eq:frictionCone}) is solely imposed for each active contact. Therefore, the collection of the inequality constraints imposed at a time instant also switches depending on the contact situations. We summarize the collection of the inequality constraints for each contact mode (that is, for each active subsystem $k$) as \\begin{equation\*}\\label{eq:inequalityConstraintsSwitch} g\_{k} (x, u) \\leq 0. \\end{equation\*} \\subsection{Optimal control problem of switched systems} We herein summarize the modeling of the rigid body system as a switched system and formulate an OCP for the system. Without loss of generality, let $\\mathcal{K} = \\left\\{ 1,..., K+1 \\right\\}$ ($K > 0$) be the given indices of active subsystems over the horizon of the OCP, i.e., $\\mathcal{K}$ is the given contact sequence. The continuous-time OCP is provided as follows. We consider a switched system comprising $K+1$ subsystems \\begin{subequations} \\begin{equation}\\label{eq:stateEquationMode} \\dot{x} (t) = f\_{k} (x(t), u(t)), \\;\\; t \\in \[t\_{k-1}, t\_{k}), \\;\\; k \\in \\mathcal{K}, \\end{equation} with state jumps and switching conditions \\begin{equation}\\label{eq:stateJumpEquationMode} x (t\_k) = \\psi\_{k-1, k} (x(t\_{k}-)), \\; p\_{k-1, k} (x(t\_{k}-)) = 0, \\;\\; j \\in \\mathcal{K}\_j, \\end{equation} and constraints \\begin{equation}\\label{eq:constraintsMode} g\_{k} (x(t), u(t)) \\leq 0, \\;\\; t \\in \[t\_{k-1}, t\_{k}\], \\;\\; k \\in \\mathcal{K}, \\end{equation} \\end{subequations} where $\\mathcal{K}\_j \\subset \\mathcal{K}$ denotes the set of contact modes that involve impacts between the system and environment at the switch from $k \\in \\mathcal{K}\_j$ to $k+1$. Subsequently, $\\mathcal{K} - \\mathcal{K}\_j$ denotes the indices that do not involve state jumps, i.e., the switch from $k \\in \\mathcal{K} - \\mathcal{K}\_j$ to $k+1$ only involve breaking the contacts. Note that we also refer to the index $k$ as \` `phase'' in this study. `$t\_0$ and $t\_{K+1}$ denote the fixed initial and terminal times of the horizon and $t\_k$, $k \\in \\left\\{ 1,..., K \\right\\}$ denotes the switching instant from phase $k$ to phase $k+1$. For a given initial state $x(t\_0) \\in \\mathbb{R}^{n\_x}$, we consider the OCP of the switched system of the form of \\begin{subequations}\\label{subeq:continuousTimeOCP} \\begin{equation}\\label{eq:costFunction} \\min\_{u(\\cdot), t\_{1},..., t\_{K}} {J} = \\; V\_f (x(t\_{K+1})) + \\sum\_{k=1}^{K+1} \\int\_{t\_{k-1}}^{t\_{k}} l\_k (x(\\tau), u(\\tau)) d \\tau \\end{equation} \\begin{align} {\\rm s.t.} \\;\\;\\; & {\\rm (\\ref{eq:stateEquationMode})-(\\ref{eq:constraintsMode})}, \\; \\notag \\\\ & t\_{k-1} + \\underline{\\Delta}\_{k} \\leq t\_{k}, \\;\\; k \\in \\mathcal{K} \\label{eq:minimumDwellTimes} \\end{align} \\end{subequations} where $V\_f (\\cdot)$ and $l\_k (\\cdot)$ are user-defined terminal cost and stage cost for phase $k$, respectively. $\\underline{\\Delta}\_{k} \\geq 0, \\; k \\in \\mathcal{K}$ is the minimum dwell-time, i.e., the last constraints in (\\ref{eq:minimumDwellTimes}) are the minimum dwell-time constraints. \\section{Model Predictive Control with Online Switching Time Optimization}\\label{section:mpc} \\subsection{Direct multiple shooting method with mesh-refinement} \\begin{figure}\[tb\] \\centering \\includegraphics\[scale=0.37\]{discretization.pdf} \\caption{Conceptual diagram of the proposed discretization method of the continuous-time OCP of a switched system. Solid lines illustrate the continuous transition of the state. The switch from phase 2 to phase 3 involves a state jump (i.e., $2 \\in \\mathcal{K}\_j$), which is illustrated as a dotted curve arrow. A white circle indicates a new grid representing the state immediately before the state jump.} \\label{fig:discretization} \\end{figure} The OCP (\\ref{subeq:continuousTimeOCP}) includes the switching instants as the optimization variables, as well as the state and control trajectory. The first key point for efficient and robust numerical computation is the discretization method of the continuous-time OCP. We discretize the continuous-time OCP using the direct multiple shooting (DMS) method \\cite{bib:DMS} to equalize the all-time steps in a phase. A conceptual diagram of the discretization method is illustrated in Fig. \\ref{fig:discretization}. We index the grid corresponding to the $k$-th switch as $i\_k$ and that immediately before the switch as $i\_k-$ if the switch involves the state jump. We then introduce $N$ grid points over the horizon, discretized state $X:= \\left\\{x\_0,..., x\_N, x\_{i\_k-},..., x\_{i\_j-} \\right\\}$, discretized control input $U:= \\left\\{ u\_0,..., u\_{N-1} \\right\\}$, and switching instants $T:= \\left\\{t\_1,..., t\_K \\right\\}$. The resultant nonlinear program (NLP) is given as \\begin{subequations}\\label{subeq:NLP} \\begin{equation}\\label{eq:NLP:cost} \\min\_{X, U, T} J = V\_f (x\_N) + \\sum\_{k \\in \\mathcal{K}} \\sum\_{i \\in \\mathcal{I}\_k} l\_k (x\_i, u\_i) \\Delta \\tau\_k \\end{equation} \\begin{align} {\\rm s.t.} \\;\\;\\; & x\_0 - \\bar{x} = 0, \\label{eq:NLP:initialStateConstraint} \\\\ & x\_i + f\_k (x\_i, u\_i) \\Delta \\tau\_k - x\_{i+1} = 0, \\;\\; i \\in \\mathcal{I}\_k, \\; k \\in \\mathcal{K}, \\label{eq:NLP:stateEquation} \\\\ & x\_{i\_k} = f\_{j} (x\_{i\_k -}), \\; p\_{j} (x\_{i\_k -}) = 0, \\;\\; k \\in \\mathcal{K}\_j, \\label{eq:NLP:stateJumpEquation} \\\\ & g\_k (x\_i, u\_i) \\leq 0, \\;\\; i \\in \\mathcal{I}\_k, \\; k \\in \\mathcal{K}, \\label{eq:NLP:inequalityConstraints} \\\\ & t\_{k-1} + \\underline{\\Delta}\_k - t\_{k} \\leq 0, \\;\\; k \\in \\left\\{ 1,..., K \\right\\} \\label{eq:NLP:STOConstraints}, \\end{align} where $\\Delta \\tau\_k$ is the time step at phase $k$, defined as \\begin{equation} \\Delta \\tau\_k:= \\frac{t\_{k} - t\_{k-1}}{N\_k}, \\;\\; k \\in \\left\\{ 1,..., K \\right\\}. \\end{equation} \\end{subequations} An advantage over the two-stage methods \\cite{bib:twoStage}, which have been applied to robot systems in \\cite{bib:twoStageApplication1, bib:twoStageApplication2}, of the NLP formulation (\\ref{subeq:NLP}) is that the local convergence of the Newton-type method for the NLP (\\ref{subeq:NLP}) is guaranteed. After solving the NLP (\\ref{subeq:NLP}), each discretization step-size $\\Delta \\tau\_k$ can change before solving it because the switching times are optimized. Therefore, after the NLP, we check the step-size $\\Delta \\tau\_k$ for the all-phase $k \\in \\mathcal{K}$. If it is too large, we perform mesh-refinement to increase the accuracy of the solution in terms of the continuous-time counterpart, i.e., we add grids on the phase $k$ where $\\Delta \\tau\_k$ is large. \\subsection{Riccati recursion to compute Newton step} We solve the NLP (\\ref{subeq:NLP}) using primal-dual interior point method \\cite{bib:nocedal} with Gauss-Newton Hessian approximation. The Newton-step computation (solution of a linear system) is then reduced to that of the unconstrained OCP by eliminating the Newton-step of the slack and dual variables of the inequality constraints. Subsequently, the Riccati recursion algorithm for the OCP of switched systems proposed in \\cite{bib:STORiccati} is adopted for the Newton-step computation. The method has the following three characteristics: \\begin{itemize} \\item Its computational time is linear-time complexity with regards to the number of the discretization grids $N$. The per Newton-step computation is approximately the same computational cost as the conventional Riccati recursion algorithm for Newton-type methods of unconstrained OCPs, which is efficient for large scale systems, therefore, it is often adopted for complicated robotic applications \\cite{bib:twoStageApplication1, bib:twoStageApplication2, bib:DDPContact, bib:crocoddyl}. \\item It only requires the positive semi-definiteness of the reduced Hessian matrix that is obtained by multiplying the null-space matrix of the Jacobian of constraints to the Hessian matrix. Therefore, the Riccati recursion algorithm can treat the NLP (\\ref{subeq:NLP}) whose Hessian matrix is inherently indefinite. Conversely, some general QP solvers require the positive definiteness of the Hessian matrix and cannot treat the NLP (\\ref{subeq:NLP}). \\item It improves the numerical stability by modifying the reduced Hessian matrix positive definite without additional computational burden. \\end{itemize} We treat the pure-state constraints (\\ref{eq:p}) efficiently within the Riccati recursion algorithm using a constraint-transformation of \\cite{bib:stateConstrainedRiccati}. Furthermore, we lift the contact-consistent forward dynamics (\\ref{eq:contactDynamics}) and impulse dynamics (\\ref{eq:impulseDynamics}) to relax the high nonlinearity of the NLP and improve convergence property, without increasing the additional computational burden \\cite{bib:liftedContactDynamics}. \\subsection{Heuristic regularization to improve convergence property} Even with the Hessian modification of the Riccati recursion algorithm \\cite{bib:STORiccati}, the Newton-step computation can be ill-conditioned owing to the non-convex nature of the NLP. We then heuristically introduce a large penalty on the update of the switching times when the iterate is not close to a local minimum. That is, we add a large constant to the diagonal element of the Hessian matrix corresponding twice to the partial derivatives with respect to a switching time. \\subsection{Minimum dwell-time constraints} \\begin{figure}\[tp\] \\centering \\includegraphics\[scale=0.23\]{minimum\_dwell\_time.pdf} \\caption{ Effects of increasing the minimum dwell-time constraints. The upper figure illustrates a situation where the switching time $t\_1$ is kept at the end of the horizon owing to the fixed minimum dwell-time. The lower figure illustrates a solution for this problem by increasing the minimum dwell-time $\\underline{\\Delta}\_{K+1}$. $t$ denotes the sampling instant, i.e., the initial time of the horizon, and $T$ denotes the length of the horizon. } \\label{fig:minimumDwellTime} \\end{figure} The minimum dwell-time constraints (\\ref{eq:minimumDwellTimes}) play an important role in practice. We observe that the convergence speed increases as the minimum dwell-time $\\underline{\\Delta}\_k$ increases, because it reduces search ranges of $t\_k$. However, too large $\\underline{\\Delta}\_k$ can reduce the optimality and ill condition the problem. Therefore, we have to carefully choose $\\underline{\\Delta}\_k$. Moreover, in MPC implementation, the optimized switching times can be procrastinated depending on the problem settings (e.g., the given contact sequence and cost function). That is, with certain problem settings, the cost of the switching is high and the switching times always lie near the terminal of the horizon. As a result, predicted discrete events (i.e., making or breaking the contacts) never happen on the real system. This issue is illustrated in the upper figure of Fig. \\ref{fig:minimumDwellTime}. To prevent this phenomenon in MPC, at each sampling time, we gradually increase the minimum-dwell time of the last phase $\\underline{\\Delta}\_{K+1}$, which is illustrated in the lower figure of Fig. \\ref{fig:minimumDwellTime}. For example, at each sampling time, we increase $\\underline{\\Delta}\_{K+1}$ as \\begin{equation}\\label{eq:minDwelltimeUpdate} \\underline{\\Delta}\_{K+1} ^{\\rm new} \\leftarrow \\underline{\\Delta}\_{K+1} + ({\\rm sampling} \\;\\, {\\rm period}). \\end{equation} \\subsection{Software implementation} We implement the proposed MPC algorithm as an open-source software \\texttt{robotoc}, an efficient optimal control solver for robotic systems \\cite{bib:robotocWeb}, which is written in C++, uses Eigen for linear algebra, OpenMP for stage-wise parallel computation of the cost, constraints, and their derivatives of the NLP, and Pinocchio \\cite{bib:pinocchio} for the rigid body dynamics and its derivatives computations. \\section{Simulation Study: Comparison to Conventional MPC with Fixed Contact Timings}\\label{section:simulation} \\subsection{Experimental settings and MPC design} We demonstrated the effectiveness of the proposed whole-body MPC with online STO over the conventional whole-body MPC with the fixed switching instants through numerical simulations. We refer to the former as \` `MPC-STO'' and the latter just as ` `MPC'' in the following. `We considered the $0.6$ m jumping of quadrupedal robot Unitree A1, a torque-controlled quadruped robot whose degree of freedom (DOF) is 12. We designed the cost functions $V\_f (\\cdot)$ and $l\_k (\\cdot)$ as simple quadratic weights on the deviation of the configuration from the reference standing pose, generalized velocity, and acceleration. Note that the acceleration is defined as the function of $x$ and $u$ as (\\ref{eq:contactDynamics}). That is, we did not impose any costs on the pre-defined jump trajectory but just specified landing contact locations by the contact constraints (\\ref{eq:p})--(\\ref{eq:b}). The jumping motions were induced mainly by these contact constraints. We imposed inequality constraints comprising the joint position, velocity, torque limits, and the polyhedral-approximated friction cone constraints (\\ref{eq:frictionCone}). We set the MPC settings as follows: the horizon length was $0.8$ s, the number of the discretization grids $N$ was 20, and the number of the Newton-type iterations per sampling time was 2. We fixed the barrier parameter of the primal-dual interior point method as $1.0 \\times 10^{-3}$ throughout the simulation, which is a common and practical strategy of suboptimal MPC \\cite{bib:MPCBoyd}. We provided the same initial guess of the solution including the switching instants to the two MPC controllers. We investigated the control results for various initial guesses of the switching instants, i.e., lift-off and touch-down times. This investigation corresponds to the situation where pre-computed optimal switching time is not appropriate owing to disturbances. We ran the simulations on physical simulator PyBullet \\cite{bib:pybullet} and observed the state directly from the simulator. The MPC-STO and MPC at a 400 Hz sampling rate (2.5 ms sampling period). In MPC-STO, we updated the minimum-dwell time constraints according to (\\ref{eq:minDwelltimeUpdate}). % In MPC-STO, we updated the minimum-dwell time constraints according to (\\ref{eq:minDwelltimeUpdate}), for each initial guesses of the switching instants. \\begin{figure\*}\[htp\] \\centering \\includegraphics\[scale=0.25\]{snapshots.png} \\caption{Snapshots of the 0.6 m jumping control simulations of quadruped robot Unitree A1 by whole-body MPC-STO (proposed) and whole-body MPC (conventional), in which the initial guesses of lift-off and touch-down times are given by 0.2 s and 0.5 s, respectively. The upper successful simulation (labeled as MPC-STO) is with the proposed whole-body MPC controller with online STO. The lower failing simulation (labeled as MPC) is with the conventional whole-body MPC controller with fixed switching times. Pictures with the same column are taken from the same simulation instant. A supplemental video is found at \\url{https://youtu.be/SureDVDFbfM}. } \\label{fig:snapshots} \\end{figure\*} \\begin{figure}\[htp\] \\centering \\includegraphics\[scale=0.75\]{sto.pdf} \\caption{Predicted switching times at each simulation time of whole-body MPC-STO (proposed) and whole-body MPC (conventional) for whole-body jumping control of quadruped robot Unitree A1 in which the initial guesses of lift-off and touch-down times are given by 0.2 s and 0.5 s, respectively.} \\label{fig:STO} \\end{figure} \\begin{figure}\[htp\] \\centering \\includegraphics\[scale=0.75\]{success.pdf} \\caption{Simulation results (success or failure) of the whole-body MPC-STO (proposed) and whole-body MPC (conventional) for whole-body jumping control of quadruped robot Unitree A1 for various initial guesses of the lift-off and touch-down times.} \\label{fig:success} \\end{figure} \\subsection{Results} Fig. \\ref{fig:snapshots} illustrates the snapshots of the simulation results in which the initial guesses of the lift-off and touch-down times are given by 0.2 s and 0.5 s, respectively. The upper five pictures are taken from the proposed whole-body MPC controller labeled as \` `MPC-STO''. `The lower five pictures are from the proposed whole-body MPC controller labeled as \` `MPC''. `As illustrated in Fig. \\ref{fig:snapshots}, the conventional MPC failed in whole-body jumping control of the quadruped, whereas our MPC-STO succeeded. % As shown in Fig. \\ref{fig:snapshots}, the conventional MPC failed in whole-body jumping control of the quadruped whereas our MPC-STO succeeded \\footnote{The supplemental video including the jumping controls is available at https://youtu.be/foo}. Fig. \\ref{fig:STO} illustrates the predicted switching times of both the proposed MPC-STO and conventional STO at each simulation time. As illustrated in Fig. \\ref{fig:STO}, the proposed method optimized the switching times immediately, which led to success in the control of the dynamic jumping motion. Fig. \\ref{fig:success} illustrates the control results of the proposed MPC-STO and conventional MPC controllers for various initial guesses of the switching times. The proposed MPC-STO succeeded more than twice as many cases as the conventional MPC, which demonstrates that the proposed method extends the ability of whole-body MPC. This means that the proposed MPC-STO can achieve various control even though there are large disturbances that make the pre-computed switching instants meaningless. The average computational time of the control updates at each sampling time of both MPC and MPC-STO was approximately 1.3 ms, i.e, each Newton-type iteration took 0.65 ms, on octa-core CPU Intel Core i9-11900H @2.50 GHz with six threads in the parallel computation of the DMS. In the failure cases of MPC-STO, the solver could not converge to the optimal solution owing to the limited number of Newton-type iterations per sampling time (2 Newton-type iterations). If we can reduce the computational time per Newton-type iteration, the controller can take a greater number of the iterations, and we then expect that MPC-STO can succeed even with worse initial guesses. Therefore, improving the computational speed is still an important future study. Note that the present MPC-STO can easily be applied to other kinds of dynamic motions. To show this, we further conducted simulations of several jumping motions. We used the almost same MPC design as the above experiments: we only changed the landing contact positions and reference pose of the configuration in the cost function. Fig. \\ref{fig:lateralAndRotationalJumping} shows the snapshots of dynamic lateral jumping, jumping to back, and rotational jumping by the proposed whole-body MPC controller. Our MPC algorithm with online STO successfully controlled these motions only with the simple cost function without efforts to construct complicated cost functions specialized to each motion or heuristics to determine the switching times. \\begin{figure}\[t\] \\centering \\includegraphics\[scale=0.21\]{lateral.png} \\vspace{2.0mm} \\includegraphics\[scale=0.21\]{back.png} \\vspace{2.0mm} \\includegraphics\[scale=0.21\]{rotation.png} \\caption{Snapshots of dynamic 0.4 m lateral jumping (upper), 0.3 m jumping to back (middle), and 30-degree yaw-rotational jumping (lower) control of quadrupedal robot Unitree A1 by whole-body MPC-STO.} \\label{fig:lateralAndRotationalJumping} \\end{figure} \\section{Hardware Experiments on Quadrupedal Robot Unitree A1}\\label{section:experiments} \\subsection{Experimental settings and controller design} We further validated the proposed MPC on the real hardware of the quadrupedal robot Unitree A1. We applied the proposed MPC for successive dynamic jumps of the quadruped robot. The overall control framework is illustrated in Fig. \\ref{fig:controller}. We implemented a state estimator to estimate the state of the floating base using encoders and an inertial measurement unit (IMU). Specifically, we estimate the contact state from joint measurements \\cite{bib:contacEstimation} and then estimate the state of the floating base by fusing IMU measurements and the contact leg kinematics as in \\cite{bib:InEKFLegged}. We also implemented a cascaded controller using the whole-body MPC-STO and joint PD controllers to compensate model-mismatches such as joint frictions and estimation errors. %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% That is, we send the desired joint angle and joint velocity computed by the MPC-STO as well as the feedforward joint torques ($q\_{\\rm J, cmd}$, $\\dot{q}\_{\\rm J, cmd}$, and $\\tau\_{\\rm ff}$ in Fig. \\ref{fig:controller}, respectively) to the build-in joint PD controller of the robot. We also utilize the state-feedback gain obtained by the Riccati recursion algorithm of the MPC-STO as the joint PD gains ($K\_P$ and $K\_D$ in Fig. \\ref{fig:controller}) because it can be seen as the optimal state-feedback gain of a linear-quadratic approximation of the NLP (\\ref{subeq:NLP}). %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% The MPC-STO and state estimator are run at 400 Hz on off-board laptop Ubuntu, with the PREEMPT RT kernel on octa-core CPU Intel Core i9-11900H @2.50 GHz with six threads in the parallel computing for the DMS in the MPC. The joint PD controller is run on the onboard PC of Unitree A1. \\begin{figure} \\centering \\includegraphics\[scale=0.37\]{controller.pdf} \\caption{Block diagram of the whole-body MPC-STO control framework of quadruped robot Unitree A1.} \\label{fig:controller} \\end{figure} \\subsection{Results} \\begin{figure\*}\[htp\] \\centering \\includegraphics\[scale=0.52\]{4\_jumps.pdf} \\caption{Snapshots of successive four-times dynamic jumping of quadruped robot Unitree A1 by the proposed whole-body MPC-STO. A supplemental video is found at \\url{https://youtu.be/SureDVDFbfM}. } \\label{fig:snapshots\_hw} \\end{figure\*} \\begin{figure}\[htp\] \\centering \\includegraphics\[scale=0.625\]{LH.pdf} \\caption{A part of the time histories of measurements and commands of the joints in LH leg in the dynamic jumping control. } \\label{fig:timeHistories} \\end{figure} Fig. \\ref{fig:snapshots\_hw} illustrates the successive four-times dynamic jumping via the proposed whole-body MPC controller. As illustrated in the figure, the proposed method successfully realized the dynamic motions of the quadruped robot. Fig. \\ref{fig:timeHistories} shows a part of the time-histories of measurements and commands of three joints in the LH-leg. It showed that each motor could not exactly track the commanded position, velocity, and torques provided by the proposed MPC due to the un-modeled factors such as joint frictions, i.e., disturbances. In addition, there could be state-estimation errors and modeling errors in the robot models. Nevertheless, the proposed controller achieved the control thanks to the fast MPC feedback and cascaded joint PD controller. % Future work is to realize longer jumps. % One of the difficulties in jumping control comes from the state estimation; in the flying phase, the leg odometry is not available and state estimation becomes inaccurate. % This is a common issue among legged motions with a flight phase. % Improving the robustness of the MPC for this type of problem is our future study. \\section{Conclusions}\\label{section:conclu} In this study, we presented a whole-body MPC of robotic systems with rigid contacts under a given contact sequence using the online STO. We treated the robot dynamics with rigid contacts as a switched system and formulated an OCP of switched systems to implement the MPC. We utilized the efficient solution algorithm for the MPC involving the STO problem that optimizes the switching times and trajectory simultaneously. The present algorithm is efficient to enable online optimization, unlike the existing methods because of their inefficiency. We demonstrated the effectiveness of the proposed MPC with online STO over the conventional MPC with fixed switching times, through numerical simulation on dynamic jumping motions of a quadruped robot. Accordingly, the proposed MPC succeeded in the control more than twice as many cases as the conventional MPC. We further conducted hardware experiments on the quadrupedal robot Unitree A1 and demonstrated that the proposed method achieves dynamic motions on the real robot. A possible limitation of our method is that it requires the pre-defined contact sequence and contact locations. The methodology for their determination and synthesis, with the proposed STO strategy are included in future studies. % \\addtolength{\\textheight}{-12cm} % This command serves to balance the column lengths % on the last page of the document manually. It shortens % the textheight of the last page by a suitable amount. % This command does not take effect until the next page % so it should come on the page before the last. Make % sure that you do not shorten the textheight too much. %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% % \\section\*{APPENDIX} % Appendixes should appear before the acknowledgment. % This work was partly supported by JSPS Kakenhi Grant Number JP15H02257. \\section\*{Acknowledgment} This work was partly supported by JST SPRING, Grant Number JPMJSP2110, and JSPS KAKENHI, Grant Numbers JP22J11441 and JP22H01510. %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% \\bibliographystyle{IEEEtran} \\bibliography{IEEEabrv, ieee} % \\begin{thebibliography}{99} % \\end{thebibliography} \\end{document} 그래 그럼 이 논문을 자세히 봐바. 여기도 whole body를 사용해서 해결하는데 impact로 인한 jump 같은것과 stance swing 이 따로 다이나믹스가 정의되는건 알겠어. 그런데 그럼 friction cone 제약조건은 input u에 대한제약조건이야 아니면 상태 x에 대한 제약조건이야? 또 이 제약조건은 언제( stance?, swing?) impose한다는거야?

---

좋은 지점 콕 집었다 👍  
이 논문에서 마찰원뿔 제약이 **뭘 기준으로** 걸리는지 정리해보면:

---

## 1\. 이 논문에서 상태랑 입력은 뭐였지?

논문 정의 다시 보면

- 상태
	$$
	x = \begin{bmatrix}q \\ v\end{bmatrix}
	$$
- 입력(컨트롤)
	$$
	u \in \mathbb{R}^m
	$$
	: **joint torque** (actuated DOF)

그리고 contact force $\lambda \in \mathbb{R}^{n_\lambda}$ 는

- $M(q)a + h(q,v) - J(q)^\top \lambda = S^\top u$
- Baumgarte 가속도 제약과 합쳐서
	$$
	\begin{bmatrix} a \\ -\lambda \end{bmatrix}
	=
	\begin{bmatrix}
	M & J^\top \\ J & 0
	\end{bmatrix}^{-1}
	\begin{bmatrix}
	S^\top u - h \\ -b(q,v)
	\end{bmatrix}
	$$
	로 **$x=(q,v)$ 와 $u$ 가 주어졌을 때 자동으로 결정되는 외력** 이야.

즉 이 세팅에서는

> $\lambda$ 는 “입력”도 아니고 “상태”도 아니고,  
> $x,u$ 에 의해 결정되는 **알제브라 변수(algebraic variable)**.

---

## 2\. 그럼 마찰원뿔 제약은 뭐에 대한 제약?

논문에서 마찰원뿔은 다음처럼 쓰여있지:

$$
\begin{bmatrix}
\lambda_x + \frac{\mu}{\sqrt{2}}\lambda_z\\
-\lambda_x + \frac{\mu}{\sqrt{2}}\lambda_z\\
\lambda_y + \frac{\mu}{\sqrt{2}}\lambda_z\\
-\lambda_y + \frac{\mu}{\sqrt{2}}\lambda_z\\
\lambda_z
\end{bmatrix} \ge 0
\tag{15}
$$

이건 **물리적으로는 100% contact force $\lambda$** 에 대한 제약이야.

하지만 이 논문의 OCP 포맷에서는 $\lambda$ 를 따로 상태/입력에 넣지 않고,  
$\lambda = \lambda(x,u)$ 로 보고

$$
g_k(x,u) \le 0
$$

안에다가 “ $\lambda(x,u)$ 가 마찰원뿔 안에 있어라” 라는 형태로 집어넣은 거야.

그래서 수학적으로 보면:

> - **형식상:** $g_k(x,u)\le 0$ 이라서 $x,u$ 에 대한 제약
> - **물리적으로:** $\lambda$ (지면 반력)에 대한 제약

이라고 보면 정확해.

(나중에 “lifted dynamics” 쓸 때는 $a,\lambda$ 를 별도의 결정변수로 들어올리고,  
(10) 같은 contact dynamics를 equality constraint로 넣는데,  
그래도 friction cone은 여전히 $\lambda$ 에 직접 걸리는 inequality야.)

---

## 3\. 이 제약은 언제 impose 하냐? (stance vs swing)

논문에 딱 써있어:

> “Note that the friction cone constraint (15) is solely imposed for each **active contact**.”

여기서 “active contact” = 그 phase에서 **stance** 인 발들.

그래서 contact mode $k$ 마다

- 그 모드에서 **지면에 붙어있는 발** 들에 대해:
	- $\mathbf{p}(q)=0$ (contact position constraint)
	- Baumgarte / no-slip 제약
	- 그 발의 $\lambda_j$ 에 대해 friction cone (15)
- **swing 발** 에 대해서는:
	- 그 발에 대한 $\lambda_j = 0$
	- $\Rightarrow$ 마찰원뿔 제약도 없음 (그냥 그 발은 힘을 안 낸다고 가정)

이를 OCP notation으로 묶어서

$$
g_k(x,u) \le 0,\quad k\in\mathcal K
$$

라고 쓴 거고, $g_k$ 안에는

- joint position/velocity/torque limit
- **해당 contact mode에서 active stance 발들의 friction cone**

만 들어가 있음.

즉 정리하면:

> - **마찰원뿔 제약은 contact force $\lambda$ 에 대한 제약**  
> 	(수학적으로는 $\lambda(x,u)$ 를 통해 $x,u$ 에 걸린 것처럼 보일 뿐)
> - **stance phase에서만**, 그 phase에서 active인 발들에 한해서 impose
> - swing phase에서는 그 발에 $\lambda=0$ 이고, friction cone constraint는 아예 안 들어감.

이게 SRBD-MPC 같이 “ $\lambda$ 를 직접 입력으로 최적화” 하는 프레임워크와 가장 큰 차이야:

- SRBD-MPC: $\lambda$ 를 decision variable로 두고 friction cone = “입력 제약”
- 여기 논문: $\lambda$ 는 동역학이 정해주는 외력, friction cone = “contact force(=알제브라 변수)에 대한 상태-입력 의존 inequality”

---

\\documentclass{article} \\usepackage{amsmath} \\usepackage{amssymb} \\usepackage{xcolor} \\pagestyle{empty} \\begin{document} \\definecolor{myred}{RGB}{200,0,0} \\newcommand{\\smalls}\[1\]{\\scriptscriptstyle #1} \\begin{equation\*} \\left\[\\begin{array}{cc} M(q) & J\_c(q)^{\\top} \\\\ J\_c(q) & 0 \\end{array}\\right\]\\left\[\\begin{array}{c} \\dot v \\\\ -\\lambda \\end{array}\\right\]=\\left\[\\begin{array}{c} S^{\\top} \\tau -h(q, v) \\\\ -b(q, v) \\end{array}\\right\] \\end{equation\*} \\end{document} 여기서 lambda를v 나 q에대해서 표현이 가능하다는거야?

---

응, \*\*“λ를 q나 v로 표현 가능하다”\*\*라는 말의 정확한 의미를 조금 조심해서 보면 좋아.

---

## 1\. 이 식에서 미지수는 누구냐?

너가 쓴 식은 (논문 표기랑 거의 동일하게)

$$
\begin{bmatrix}
M(q) & J_c(q)^{\top} \\
J_c(q) & 0
\end{bmatrix}
\begin{bmatrix}
\dot v \\
-\lambda
\end{bmatrix}
=
\begin{bmatrix}
S^{\top} \tau - h(q,v) \\
- b(q,v)
\end{bmatrix}
$$

행렬 곱을 풀어 쓰면

$$
\begin{aligned}
M(q)\,\dot v - J_c(q)^{\top} \lambda &= S^{\top}\tau - h(q,v) \quad (1)\\
J_c(q)\,\dot v &= -b(q,v) \quad\quad\quad\quad\quad\quad\ (2)
\end{aligned}
$$

여기서

- **알려진 것(주어짐)**:
	- $q, v$ (현재 상태)
	- $\tau$ (네가 MPC가 낸 joint torque 입력)
- **미지수**:
	- $\dot v$ (가속도)
	- $\lambda$ (contact force)

즉 이 방정식은  
“주어진 $(q,v,\tau)$ 에 대해 $(\dot v, \lambda)$ 를 동시에 푸는 **선형 시스템** ”이야.

---

## 2\. λ를 q,v,τq,v,\\tau의 함수로 쓸 수 있냐?

네. KKT 블록 행렬이 비특이(invertible)라고 가정하면

$$
\begin{bmatrix}
\dot v \\ -\lambda
\end{bmatrix}
=
\begin{bmatrix}
M & J^\top\\
J & 0
\end{bmatrix}^{-1}
\begin{bmatrix}
S^\top \tau - h(q,v)\\
-b(q,v)
\end{bmatrix}
$$

이니까, 수학적으로

$$
\lambda = \lambda(q, v, \tau)
$$

로 **명시적인 함수** 로 쓸 수 있어.  
조금 더 풀어서 쓰면 (Schur complement):

1. (1)에서
	$$
	\dot v = M^{-1}\big(S^\top \tau - h(q,v) + J^\top\lambda\big)
	$$
2. 이걸 (2)에 대입:
	$$
	J M^{-1}\big(S^\top \tau - h + J^\top\lambda\big) = -b
	$$
	 
	$$
	(J M^{-1} J^\top)\,\lambda = -b - J M^{-1}(S^\top \tau - h)
	$$
3. 따라서
	$$
	\lambda(q,v,\tau)
	= (J M^{-1} J^\top)^{-1}\Big(-b(q,v) - J M^{-1}\big(S^\top \tau - h(q,v)\big)\Big)
	$$

이게 “λ를 q,v,τ로 표현한 것”이야.

---

## 3\. 그런데 “q나 v에 대해서만” 표현이 되냐?

여기서 중요한 포인트:

- 일반적인 **동적 상황** 에서는  
	$\lambda$ 는 **반드시** $\tau$ 에도 의존해.
	- $\tau$ 를 크게 걸면 같은 자세에서도 지면 반력이 달라짐 (당연히).
- 그래서 보통은
	$$
	\lambda = \lambda(q, v, \tau)
	$$
	라고 보는 게 정확해.

특수한 경우에는:

- **정적 평형** (quasi-static, $\dot v \approx 0$ )
	- 특정한 토크 분배 전략을 쓰면  
		$\lambda$ 를 “거의 q만의 함수”처럼 보고 static balance 문제로 푸는 경우도 있지만,  
		이 논문/whole-body MPC 컨텍스트에서는 그렇게 단순화 안 해.

---

## 4\. 그래서 결론 정리

> ✅ **예**, 위 식 덕분에 $\lambda$ 는 $q, v, \tau$ 의 함수로 “표현 가능”하다는 말이 맞아.  
> (KKT 블록 행렬이 invertible이라는 가정 하에)
> 
> ❌ 하지만 $\lambda$ 를 보통 “q만의 함수” 또는 “v만의 함수”로 보는 건 일반적인 동적 상황에선 틀리고,  
> **항상 입력 토크 $\tau$** 에도 의존한다고 보는 게 맞아.

그래서 논문에서 friction cone 제약을 $g_k(x,u)\le 0$ 형태로 쓰는 게 가능해지는 거고,  
여기서 $g_k$ 안에는 사실

$$
\lambda(q,v,\tau)
$$

가 들어있다고 이해하면 돼.

---

of (a) Separating, (b) Clamping, and (c) Sliding 이 동작들은 뭐야?

---

좋은 포인트 짚었다 😄  
이 세 개는 “접촉이 지금 어떤 모드에 있는지”를 구분할 때 쓰는 **contact mode** 이름이야:

- (a) Separating
- (b) Clamping
- (c) Sliding

다 궤적 최적화 / contact dynamics / complementarity 모델에서 맨날 나오는 그 셋.

발이 바닥이랑 접촉하는 상황을 떠올리면서 설명해볼게.

---

## 기본 세팅 (발–지면 접촉 한 점 기준)

보통 한 contact에 대해 이런 걸 본다고 생각하면 돼:

- $\phi(q)$ : 발과 지면 사이의 **간격(distance)** (normal 방향)
	- $\phi(q) > 0$ : 떨어져 있음 (공중)
	- $\phi(q) = 0$ : 딱 닿아 있음 (접촉)
- $\dot\phi(q,v)$ : 그 간격의 시간 미분 → **normal 속도**
- $v_t$ : 접촉점의 **tangential (미끄러지는) 속도**
- $\lambda_n$ : normal 방향 contact force (지면이 미는 힘, 위로)
- $\lambda_t$ : tangential 방향 마찰력 (마찰)

---

## (a) Separating — 분리 모드

**의미**: 이미 떨어져 있거나, 지금 떨어져 나가고 있는 상태.

조건을 말로 풀면:

- 간격 양수:
	- $\phi(q) > 0$ (공중에 있음)
- normal contact force 없음:
	- $\lambda_n = 0$ (멀리 있는데 지면이 밀 수는 없으니까)
- tangential 힘도 없음:
	- $\lambda_t = 0$

물리적으로는:

- 로봇 발이 **공중에 있는 swing phase**,
- 또는 막 바닥에서 떨어져 나가는 중 → 더 이상 지면에서 힘 못 받는 상태.

그래서 separating은 “ **접촉이 깨져서, 아무 힘도 안 받는 상태** ”라고 보면 돼.

---

## (b) Clamping — 붙어서 고정(= sticking, sticking contact)

“clamping”은 논문마다 표현이 약간 다른데, 여기서는 보통 **“발이 바닥에 딱 붙어서 안 미끄러지는 상태”** 를 말해.

조건 느낌:

- 닿아 있음:
	- $\phi(q) = 0$
- normal 속도도 0 (바닥을 뚫거나 떨어지지도 않음):
	- $\dot\phi(q,v) = 0$
- tangential 속도도 0 (발이 미끄러지지 않음):
	- $v_t = 0$
- 마찰력은 **마찰원뿔 내부** 에 있음:
	- $\sqrt{\lambda_{t,x}^2 + \lambda_{t,y}^2} < \mu \lambda_n$

즉:

> **발이 바닥에 딱 “붙어서(clamped)” 움직이지 않는 상태**  
> → 지면은 수직 힘 + 필요한 만큼의 마찰력으로 발을 “잡고 있음”.

이게 우리가 보통 말하는 **stance + no slip** 상태야.  
quadruped에서 지지발(stance leg)이 잘 붙어 있는 구간.

---

## (c) Sliding — 미끄러지는 접촉 모드

이건 **“닿아는 있는데, 옆으로 미끄러지는 상태”**.

조건은:

- 여전히 접촉 중:
	- $\phi(q) = 0$
- normal 속도는 0 (바닥을 뚫거나 떨어지는 건 아님):
	- $\dot\phi(q,v) = 0$
- 근데 tangential 속도는 0이 아님:
	- $v_t \neq 0$ (발이 옆으로 쓱 미끄러짐)
- 마찰력은 마찰원뿔 **경계** 위에 있음:
	- $\sqrt{\lambda_{t,x}^2 + \lambda_{t,y}^2} = \mu \lambda_n$
	- 방향은 slip 방향의 **반대** (Coulomb friction)

즉:

> 발이 지면에 닿아 있는데, 마찰이 부족해서 **버티지 못하고 미끄러지는 상태**.

예:

- 로봇이 너무 큰 push를 줘서 발이 뒤로 밀려나는 상황
- 지면 마찰계수가 낮아서 slip이 발생하는 경우

---

## 세 가지를 한 줄로 요약하면

- **Separating**
	- 접촉 끊김: 발이 공중, contact force 0.
- **Clamping (sticking)**
	- 접촉 + 안 미끄러짐: 발이 바닥에 붙어서 고정, 마찰력은 cone 내부.
- **Sliding**
	- 접촉 + 미끄러짐: 발이 닿아 있지만 미끄러지고, 마찰력은 cone 경계(최대 마찰).

---

만약 지금 보고 있는 그림/표가 complementarity 기반 contact 모델 얘기라면 보통 이렇게 생각하면 돼:

- contact normal에 대해: “접촉 vs 분리” → separating vs (clamping or sliding)
- tangential 방향에 대해: “stick vs slip” → clamping vs sliding

그래서 조합해서 저 세 가지 모드가 나오는 것이라고 보면 된다.

필요하면, 이 세 모드를 complementarity 조건(⊥)으로 쓰는 수식 버전도 같이 정리해줄게.

---

이 세 모드를 complementarity 조건(⊥)으로 쓰는 수식 버전도 같이 정리해줘

---

좋지, 이제 수식으로 한 번 깔끔하게 정리해보자 😊  
(⊥ 는 **complementarity**: “둘 다 ≥0 이고, 곱이 0” 이라는 뜻으로 쓸게.)

먼저 notation부터 통일하자:

- $\phi(q)$ : 접촉점 normal 방향 **간격** (gap 함수)
	- $\phi(q) > 0$ : 떨어져 있음 (separating)
	- $\phi(q) = 0$ : 딱 닿아 있음 (contact)
- $v_n$ : normal 속도 (간단히 $v_n = \dot\phi(q,v)$ 라고 생각)
- $v_t$ : tangential 속도 벡터 (2D 또는 3D 평면 속도)
- $\lambda_n$ : normal contact force (수직 반력, $\lambda_n \ge 0$ )
- $\lambda_t$ : tangential friction force 벡터
- $\mu$ : 마찰계수

그리고  
$a \perp b$ 는 항상

$$
a \ge 0,\quad b \ge 0,\quad a^\top b = 0
$$

를 의미한다고 약속.

---

## 1\. Normal 방향: “separating vs 접촉” complementarity

가장 기본적인 complementarity는 **간격과 normal 힘** 사이에서:

$$
\phi(q) \;\ge 0,\qquad \lambda_n \;\ge 0,\qquad \phi(q) \;\perp\; \lambda_n.
$$

이 한 줄이 **두 가지 모드** 를 동시에 표현해:

- **Separating 모드** (공중, contact 없음)
	- $\phi(q) > 0 \Rightarrow \lambda_n = 0$
- **Contact 모드** (붙어 있음)
	- $\phi(q) = 0 \Rightarrow \lambda_n \ge 0$

여기서 “contact 모드” 안에서 다시

- (b) Clamping (stick)
- (c) Sliding (slip)  
	으로 나누는 거야.

---

## 2\. Tangential 방향: “stick vs slip”을 complementarity로 쓰기

Coulomb 마찰을 complementarity로 쓰는 전형적인 방법 중 하나가:

- **마찰원뿔 제약**:
	$$
	\|\lambda_t\| \le \mu \lambda_n
	$$
- 여기에 slack 변수
	$$
	s := \mu\lambda_n - \|\lambda_t\| \;\ge 0
	$$
- 그리고 이것과 **tangential 속도 크기** $\|v_t\|$ 를 complementarity로 묶어:
$$
s \;\ge 0,\quad \|v_t\| \;\ge 0,\quad s \;\perp\; \|v_t\|.
$$

즉,

$$
\boxed{
0 \le \mu \lambda_n - \|\lambda_t\| \;\perp\; \|v_t\| \ge 0
}
$$

이 한 줄이 바로 “stick vs slip”을 동시에 표현하는 complementarity 조건이야.

이걸 해석하면:

- $\|v_t\| = 0$ 이면 →
	$$
	\mu\lambda_n - \|\lambda_t\| \ge 0 \quad\Rightarrow\quad \|\lambda_t\| \le \mu\lambda_n
	$$
	→ **stick(clamping)**: 미끄러지지 않고 마찰력은 cone 안쪽.
- $\|v_t\| > 0$ 이면 →  
	complementarity 때문에 $\mu\lambda_n - \|\lambda_t\| = 0$ , 즉
	$$
	\|\lambda_t\| = \mu\lambda_n
	$$
	→ **sliding**: 마찰력이 최대치(원뿔 경계)로 올라감.

그리고 sliding일 때는 방향까지:

$$
\lambda_t = - \mu \lambda_n \frac{v_t}{\|v_t\|}
$$

이렇게 써서 “속도 방향의 반대로, 크기는 $\mu\lambda_n$ ” 라고 따로 명시하는 게 일반적이야.

---

## 3\. 세 모드를 complementarity 관점에서 정리

이제 (a), (b), (c) 세 모드를 complementarity 식으로 정리하면:

### (a) Separating (분리 모드)

- Normal complementarity로부터:
	$$
	\phi(q) > 0,\quad \lambda_n = 0
	$$
- 따라서 마찰도 없음:
	$$
	\lambda_t = 0
	$$

→ 발이 공중 / 접촉 없음.

---

### (b) Clamping (sticking contact)

1. **접촉 중** (normal complementarity에서 contact branch):
	$$
	\phi(q) = 0,\quad \lambda_n \ge 0
	$$
2. **no-bounce (완전 비탄성 접촉)**:
	$$
	v_n = \dot\phi(q,v) = 0
	$$
3. **stick 조건 (tangential)**:  
	$\|v_t\| = 0$ 이어야 하고  
	위 complementarity에서
	$$
	\|v_t\| = 0 \Rightarrow \mu\lambda_n - \|\lambda_t\| \ge 0
	$$
	so,
	$$
	\|v_t\| = 0,\quad \|\lambda_t\|\le \mu\lambda_n
	$$

요약하면

$$
\boxed{
\phi(q)=0,\quad v_n = 0,\quad v_t = 0,\quad
\lambda_n \ge 0,\quad \|\lambda_t\|\le \mu\lambda_n
}
$$

이게 (b) clamping 모드야.

이 모드는 사실상 complementarity 시스템에서

- normal쪽: $0 \le \phi(q) \perp \lambda_n \ge 0$ 의 “ $\phi=0$ ” branch
- tangential쪽: $0 \le \mu\lambda_n-\|\lambda_t\| \perp \|v_t\|\ge 0$ 의 “ $\|v_t\|=0$ ” branch  
	로 자연스럽게 나오는 케이스.

---

### (c) Sliding (slip contact)

1. 여전히 **접촉**:
	$$
	\phi(q) = 0,\quad \lambda_n \ge 0
	$$
2. no-bounce:
	$$
	v_n = 0
	$$
3. **slip 조건 (tangential)**:  
	complementarity에서 $\|v_t\|>0$ 이면
	$$
	\mu\lambda_n - \|\lambda_t\| = 0 \Rightarrow \|\lambda_t\| = \mu\lambda_n
	$$
	게다가 Coulomb law 때문에
	$$
	\lambda_t = -\mu\lambda_n \frac{v_t}{\|v_t\|}
	$$

정리하면

$$
\boxed{
\phi(q)=0,\quad v_n = 0,\quad \|v_t\|>0,\quad
\lambda_n \ge 0,\quad \|\lambda_t\| = \mu\lambda_n,\quad
\lambda_t = -\mu\lambda_n \dfrac{v_t}{\|v_t\|}
}
$$

이게 (c) sliding 모드에 해당.

---

## 4\. 전체 complementarity 시스템으로 묶어서 보면

요걸 한 번에 쓰면 사실 딱 두 줄이야:

1. **normal contact / separation:**
	$$
	0 \le \phi(q) \;\perp\; \lambda_n \ge 0
	$$
2. **stick / slip 마찰:**
	$$
	0 \le \mu\lambda_n - \|\lambda_t\| \;\perp\; \|v_t\| \ge 0
	$$

그리고 sliding일 때만

$$
\lambda_t = -\mu\lambda_n \dfrac{v_t}{\|v_t\|}
$$

같은 “방향 조건”을 추가.

이 두 줄의 complementarity 시스템이 case를 자동으로 나누어 줘:

- $\phi>0 \Rightarrow \lambda_n=0 \Rightarrow \lambda_t=0$ → **separating**
- $\phi=0$ 이고
	- $\|v_t\|=0 \Rightarrow \|\lambda_t\|\le \mu\lambda_n$ → **clamping(stick)**
	- $\|v_t\|>0 \Rightarrow \|\lambda_t\|= \mu\lambda_n$ → **sliding**

---

원하면, 이걸 “impulse 버전” (impact 시 $v_n^+$ , normal impulse $\gamma_n$ 또는 $\Lambda$ )에 대해서도

$$
0 \le v_n^+ \;\perp\; \gamma_n \ge 0
$$

같은 식으로 다시 써줄 수도 있어.  
지금은 quasi-static/continuous force 관점 위주로만 정리해봤어.

---

The complementary-based contact model imposes a hard-constraint in the optimization problem, instead of relaxation of contact forces that allow them to act at a distance (e.g. CIO approach). Note that it might generate dynamically infeasible trajectories. These type of constraints represent the combinatorial nature by describing them as orthogonal and positive. For example a contact model can be described as: $$ 0 \\leqslant \\lambda\_i^{\\hat{n}} \\perp \\phi\_i(\\mathbf{q}) \\geqslant 0 $$ where $\\lambda\_i^{\\hat{\\hat{n}}}$ is the contact force acting along the surface normal at the $i^{\\text {th }}$ end-effector (i.e. contact point) and $\\phi\_i(\\mathbf{q})$ is the signed distance between the $i^{\\text {th }}$ contact point $\\mathbf{x}\_i$ and the surface $\\mathcal{S}\_i$ given a joint position $\\mathbf{q}$. The trajectory optimization problem could be solved using direct and shooting methods. A shooting method can be plagued by poorly conditioned gradients, which is why direct methods are widely used for planning in robotic systems. Posa et al. \[71\] posed it as direct transcription method and included complementary constraints, i.e. the contact forces are part of the decision variables. In the literature, this kind of problems are called MPCC. $$ \\min \_{h, \\mathbf{q}\[k\], \\mathbf{u}\[k\], \\boldsymbol{\\lambda}\[k\]} \\phi(\\mathbf{q}\[k\])+h \\sum\_{k=1}^N \\mathcal{L}(\\mathbf{q}\[k-1\], \\boldsymbol{\\tau}\[k\], \\boldsymbol{\\lambda}\[k\]) $$ which is subject to full dynamic constraints and contact model constraints. They transcribe the full dynamic constraint by applying an Euler-backward integration rule. 이건 어떤 논문의 일부야. 왜 슈팅 메서드에서는 poor conditioned gradient를 갖을 수 있다고 명시했는지 너의 리서치능력을 사용해서 수학적으로 알려줘

---

요 문장은 그냥 “shooting은 구리다”가 아니라, **수학적으로 gradient가 거의 항상 ill-conditioned가 되기 쉬운 구조** 라서 그렇다고 말하는 거예요.  
조금 차근차근, 수식으로 왜 그런지 볼게요.

---

## 1\. 여기서 말하는 “shooting method”가 뭔지 먼저 정리

문맥상 말하는 shooting은 **direct single shooting** (혹은 multiple shooting 포함) 같은 “shooting 계열”이고,  
“direct methods”는 **direct transcription / collocation / multiple shooting** 류를 통칭한다고 보면 됩니다.

간단한 이산화 OCP를 생각해 보자:

$$
x_{k+1} = f(x_k,u_k), \quad x_0 \text{ given}, \quad k = 0,\dots,N-1
$$
 
$$
J(U) = \Phi(x_N) + \sum_{k=0}^{N-1} \ell(x_k,u_k),
\quad U = (u_0,\dots,u_{N-1})
$$
- **single shooting**:  
	결정변수는 $U$ 만, $x_k$ 는
	$$
	x_{k+1} = f(x_k,u_k)
	$$
	를 forward integrate 해서 얻음 →  
	$J$ 는 “controls만의 함수” $J(U)$ .
- **direct transcription**:  
	각 grid의 state도 결정변수:  
	$\{x_k,u_k\}_{k=0}^{N-1}$ 전부를 변수로 잡고
	$$
	x_{k+1} - f(x_k,u_k) = 0
	$$
	을 equality constraint로 둠.

문장 “shooting은 poorly conditioned gradients”의 핵심은:

> single shooting에서는 $\nabla_U J(U)$ 가 **시간 전체에 걸친 dynamics Jacobian의 곱** 이 들어가서,  
> 그 곱 때문에 gradient가 쉽게 **폭발 / 소멸** → ill-conditioned.

---

## 2\. sensitivity를 써서 gradient 구조를 직접 보면

이산 시스템에서 작은 변화 $\delta u_j$ 가 state에 어떻게 전파되는지 보자:

$$
x_{k+1} = f(x_k,u_k)
$$

선형화:

$$
\delta x_{k+1} = f_x(x_k,u_k)\,\delta x_k \;+\; f_u(x_k,u_k)\,\delta u_k
$$

여기서 $A_k := f_x(x_k,u_k),\; B_k := f_u(x_k,u_k)$ .

초기조건 $x_0$ 는 고정 → $\delta x_0 = 0$ .

그러면 재귀적으로:

$$
\delta x_1 = B_0 \delta u_0
$$
 
$$
\delta x_2 = A_1 \delta x_1 + B_1 \delta u_1
= A_1 B_0 \delta u_0 + B_1 \delta u_1
$$

일반적으로,

$$
\delta x_k
= \sum_{j=0}^{k-1} \Phi_{k,j+1} B_j \,\delta u_j
$$
 
$$
\Phi_{k,j+1} := A_{k-1}A_{k-2}\cdots A_{j+1}
\quad (\text{state transition Jacobian})
$$

이제 cost $J(U)$ 에 대한 gradient는 대략

$$
\frac{\partial J}{\partial u_j}
= \sum_{k\ge j} \frac{\partial \ell_k}{\partial x_k} 
  \frac{\partial x_k}{\partial u_j}
  + \frac{\partial \ell_j}{\partial u_j}
$$
 
$$
\frac{\partial x_k}{\partial u_j} = \Phi_{k,j+1} B_j
$$

즉 **모든 gradient가 $\Phi_{k,j+1}$ 같은 “Jacobian 곱”을 포함** 함.

여기서 핵심:  
$\Phi_{k,j+1} = A_{k-1}\dots A_{j+1}$ 의 스펙트럼(고유값) 구조에 따라

- $\| \Phi_{k,j+1} \|$ 가 **지수적으로 커지거나**
- **지수적으로 작아질 수 있음.**

---

## 3\. 1D linear toy example로 보면 직관이 확 박혀요

가장 단순한 예:

$$
x_{k+1} = ax_k + bu_k, \quad x_0 \text{ given}
$$
 
$$
J(U) = \frac{1}{2}(x_N - x^\star)^2
+ \frac{r}{2}\sum_{k=0}^{N-1} u_k^2
$$

이때:

$$
x_k = a^k x_0 + \sum_{j=0}^{k-1} a^{k-1-j} b u_j
$$

그러면 sensitivity:

$$
\frac{\partial x_N}{\partial u_j} = a^{N-1-j} b
$$

따라서 gradient:

$$
\frac{\partial J}{\partial u_j}
= (x_N - x^\star)\, a^{N-1-j} b + r u_j
$$

여기서 $a$ 가 1보다 크거나 작으면?

- $|a|>1$ (불안정 시스템):  
	앞쪽 control에 대한 sensitivity는 $a^{N-1-j}$ 때문에 **엄청 커짐**  
	→ 어떤 $j$ 에서는 gradient가 $10^6$ , 어떤 $j$ 에서는 $10^{-3}$ 이런 식.
- $|a|<1$ (수렴 시스템):  
	반대로 초기에 준 control의 영향은 $a^{N-1-j}$ 때문에 **완전히 사라짐**  
	→ 어떤 방향은 gradient가 거의 0 → Hessian의 작은 고유값 → ill-conditioned.

즉 Jacobian $\frac{\partial x_N}{\partial U}$ 의 singular value들이  
지수적으로 퍼져버림 → condition number 폭발.

이게 바로 “gradient가 ill-conditioned”라는 말의 정확한 수학적 의미:

- $\nabla J(U)$ 의 각 성분 스케일이 **시간에 따라 엄청 다르고**
- 그 결과 Hessian (혹은 Gauss–Newton 근사)도 컨디션 넘버가 매우 커짐  
	→ Newton / SQP / interior-point step이 안정적으로 안 나옴.

이 현상은 사실 RNN에서의 **vanishing / exploding gradient** 랑 완전히 같은 구조예요  
(시간에 따라 Jacobian을 곱해 나가니까).

---

## 4\. contact / complementarity까지 가면 더 최악

너가 인용한 식:

$$
0 \le \lambda_i^{\hat{n}} \;\perp\; \phi_i(q) \ge 0
$$
- $\phi_i(q)$ : 발–지면 signed distance
- $\lambda_i^{\hat n}$ : normal 방향 contact force

shooting formulation에서는 결정변수가 $U$ (혹은 $U,\Lambda$ )이고,

- $q_k(U)$ , $\lambda_k(U)$ 는 dynamics + contact 모델을 한 번에 “쭉” 통과시킨 결과.
- 접촉이 생기는 시점에서는 $\phi(q)\approx 0$ , $\lambda \approx 0$ 근처에서  
	complementarity constraint가 들어감.

문제:

1. **hybrid / non-smooth**  
	$f(x,u)$ 자체가 contact on/off에 따라 모드가 바뀌고,  
	impact까지 포함하면 state jump map $\psi(x^-)$ 도 있음.  
	→ 작은 control perturbation이
	- contact 타이밍을 크게 바꾸거나
	- 어떤 step에서는 contact가 생겼다가 사라지는 모드 변화 유발
	→ $J(U)$ 가 거의 “piecewise smooth” 혹은 아예 non-smooth.  
	shooting에서 한 번에 다 곱해버리면 이 non-smooth성이 gradient에 그대로 들어옴.
2. **complementarity의 Jacobian**  
	interior-point나 penalty로 풀 때는
	$$
	\lambda_i^{\hat n}\phi_i(q) \approx 0
	$$
	같은 term이 Lagrangian에 들어가는데,  
	$\phi$ 와 $\lambda$ 둘 다 0 근처면 이 term의 도함수 구조가 거의 rank-deficient/near-singular.  
	shooting에서는 이게 또 $\frac{\partial (q,\lambda)}{\partial U}$ 안에 곱해져 들어감.

즉

> “already bad” (Jacobian product) × “non-smooth + near-singular complementarity”  
> → gradient / Hessian이 **거의 쓰레기 수준의 conditioning** 이 되기 쉽다.

그래서 인용한 논문도

> “shooting method can be plagued by poorly conditioned gradients,  
> hence direct methods are widely used …”

라고 한 거고, Onol et al. 같은 CITO 논문들도  
“gradient 기반 방법이 contact 때문에 수렴이 어렵다 → VSCM 같은 smooth contact model로 완화”  
같은 이야기를 합니다.

---

## 5\. 왜 direct transcription은 좀 더 잘 버티냐?

direct transcription / collocation에서는

- 각 grid에 $x_k$ 를 **독립 변수** 로 두고
- local한 constraint
	$$
	x_{k+1} - f(x_k,u_k) = 0
	$$
	만 걸어줌.

그러면 Jacobian 구조가

- 대각/대각-하부 banded 구조 (block-tridiagonal 비슷)
- state transition product $\Phi_{k,j+1}$ 가 explicit하게 나타나지 않고,  
	KKT 시스템을 푸는 과정에서 “local하게” sensitivities가 계산됨  
	(Riccati recursion, sparse QP solver 등).

그래서

- long horizon / 약간 불안정한 시스템 / contact가 있어도  
	conditioning이 상대적으로 훨씬 덜 망가짐.
- 물론 complementarity 때문에 여전히 힘들지만,  
	적어도 “Jacobians의 지수적 곱”이라는 구조적 문제는 피함.

---

## 6\. 요약

질문한 문장 “shooting method는 poorly conditioned gradients에 시달릴 수 있다”의  
수학적 의미를 정리하면:

1. single shooting에서는 cost $J(U)$ 의 gradient가
	$$
	\frac{\partial x_k}{\partial u_j}
	= A_{k-1}\cdots A_{j+1} B_j
	$$
	같은 **Jacobian product** 를 포함.
2. 이 product는 시스템의 stability / stiffness에 따라  
	지수적으로 크거나 작아질 수 있고,  
	→ gradient 성분 간 스케일 차이가 엄청 커짐  
	→ Hessian / Gauss–Newton matrix의 condition number가 커져서  
	Newton/SQP/내부점법 step이 불안정.
3. contact-implicit OCP의 경우,
	- 모드 전환(stance/swing, impact) 때문에 dynamics가 hybrid / non-smooth,
	- complementarity constraints는 Jacobian을 거의 singular로 만들기 쉬움,
	- 이 모든 게 $\Phi_{k,j+1}$ 곱과 합쳐져서 gradient가 “숫자적으로 엉망”이 되기 좋음.
4. 그래서 요즘 로봇 planning에서는  
	direct transcription / collocation / multiple shooting 같은 **direct methods** 를 쓰고,  
	shooting은 잘 써봐야 초기화 or 짧은 horizon, linear/quadratic 근사(iLQR) 등에 국한됨.

---

만약 원하면,

- 이걸 CITO + iLQR, 또는 너가 보고 있는 Katayama/Ohtsuka의 switched OCP 구조에 딱 맞춰서  
	실제 Jacobian/Hessian block 구조를 그려가면서 “어디서 conditioning이 나빠지는지”도 한 번 dissect 해볼 수 있어.

---

아니 여기선 내가 예전에 줬던 zachary manchester의 contact implicit variational integrator의 문제정의에대해 말하고있는거야. complementarity 조건이 있는 문제가 왜 특히 direct 방법 말고 ilqr같은 shooting method는 왜 plagued by poorly conditioned gradients인지 궁금한거야

---

좋은 포인트 짚었어. 요 문장은 사실 “왜 contact-implicit + complementarity 문제는 iLQR 같은 shooting 계열에 특히 안 어울리냐”를 돌려 말한 거라 보면 돼. 수학적으로 하나씩 뜯어볼게.

---

## 1\. 기본 세팅: contact-implicit + complementarity = MPCC

맨체스터 contact-implicit VI 계열이든 Posa 스타일이든, 핵심 구조는 다 비슷해:

- 상태(또는 이산 VI 상태): $x_k$
- 제어: $u_k$
- 접촉 힘(또는 임펄스): $\lambda_k$
- 비관통 거리(서피스 normal 방향): $\phi(q_k)$

보통 한 contact에 대해 다음 보완(complementarity) 조건을 둬:

$$
0 \le \lambda_k^{n} \;\perp\; \phi(q_k) \ge 0
$$

즉

- $\lambda_k^n \ge 0$ (normal 힘은 압축만, 당기는 힘 없음)
- $\phi(q_k) \ge 0$ (penetration 없음)
- $\lambda_k^n \, \phi(q_k) = 0$ (붙어 있으면 힘>0, 떨어지면 힘=0)

이걸 포함한 최적화는 **MPCC (Mathematical Program with Complementarity Constraints)** 가 되고, MPCC는 일반적으로 KKT 정규성(LICQ 등)이 깨져 있어서 KKT 시스템이 거의/완전 특이(singular)해진다는 게 잘 알려져 있음.

이 “KKT가 특이해진다”는 게 바로 gradient가 badly conditioned 되는 근본 원인이다.

---

## 2\. 보완 조건이 왜 Jacobian을 병신(?)으로 만드는지 (엄밀하게)

아주 단순한 1개 contact만 보자. 변수는 $(q,\lambda)$ . 제약은:

$$
\begin{aligned}
&g_1(q,\lambda) := \phi(q) \ge 0,\\
&g_2(q,\lambda) := \lambda \ge 0,\\
&g_3(q,\lambda) := \lambda \, \phi(q) = 0.
\end{aligned}
$$

해(solution)에서 contact가 “붙어 있는 상태”라고 하면

$$
\phi(q^\star) = 0, \quad \lambda^\star > 0.
$$

이때 활성(active) 제약은:

- $g_1(q^\star,\lambda^\star)=0$ (거리 0)
- $g_3(q^\star,\lambda^\star)=0$ (보완 제약)

각 제약의 gradient는

$$
\nabla g_1 =
\begin{bmatrix}
\nabla \phi(q^\star) \\
0
\end{bmatrix},\qquad
\nabla g_3 =
\begin{bmatrix}
\lambda^\star \nabla \phi(q^\star) \\
\phi(q^\star)
\end{bmatrix}
=
\begin{bmatrix}
\lambda^\star \nabla\phi(q^\star) \\
0
\end{bmatrix}
= \lambda^\star \nabla g_1.
$$

즉 **두 활성 제약의 gradient가 선형 종속** 이야. 그래서:

- LICQ(Linear Independence Constraint Qualification) 실패
- 활성 제약 Jacobian $J_c$ 의 rank가 떨어짐
- KKT 행렬
	$$
	\begin{bmatrix}
	H & J_c^\top\\
	J_c & 0
	\end{bmatrix}
	$$
	가 거의/완전히 특이

이 “특이한 KKT를 매 step마다 풀어야” 하는 구조가 바로 contact-implicit + complementarity의 본질적인 난점이야.

---

## 3\. Shooting(iLQR)에서 gradient가 어떻게 만들어지는지

이제 shooting 계열(특히 iLQR)에서 gradient가 어떻게 생기는지를 보자.

### 3.1. step 당 implicit contact solve

VI 기반 contact-implicit이면, 한 step에 대해 보통 이런 implicit 방정식을 갖고 있어:

$$
F(z_k, x_k, u_k) = 0,
$$

여기서

- $x_k$ : 현재 상태
- $u_k$ : 제어
- $z_k$ : 다음 상태 + 접촉 변수 묶음 (예: $z_k = (x_{k+1}, \lambda_k)$ )

즉, dynamics + contact 조건(보완 포함)이 한꺼번에 $F=0$ 안에 들어가고,

$$
z_k = z_k(x_k, u_k)
$$

는 이 implicit 방정식의 해로 정의됨.

Shooting에서는 $x_{k+1}$ 를

$$
x_{k+1} = f(x_k, u_k)
$$

처럼 보고 싶은데, 실제로는 $f$ 가 저 implicit solve의 결과:

$$
x_{k+1}(x_k,u_k) = \Pi_x\big(z_k(x_k,u_k)\big)
$$

( $\Pi_x$ 는 “ $z_k$ 에서 상태 부분만 뽑아오는” 투영)

### 3.2. 암시함수 정리와 Jacobian

암시함수 정리에 따라

$$
\frac{\partial z_k}{\partial(x_k, u_k)}
= -\left(\frac{\partial F}{\partial z_k}\right)^{-1}
\begin{bmatrix}
\frac{\partial F}{\partial x_k} & \frac{\partial F}{\partial u_k}
\end{bmatrix}.
$$

여기서 문제가 되는 건

$$
\frac{\partial F}{\partial z_k}
$$

이 **바로 contact + complementarity까지 포함한 KKT 형태의 Jacobian** 이라는 것.

위 2번에서 본 것처럼, complementarity가 active일 때 이 Jacobian은 거의 특이해서 condition number가 엄청 커진다. 즉

$$
\left(\frac{\partial F}{\partial z_k}\right)^{-1}
$$

의 norm이 크게 튀거나, 어떤 방향에는 거의 0이 되어버림.

그 결과

$$
\frac{\partial x_{k+1}}{\partial u_k}
$$

의 스케일이 엄청나게 크거나(폭발) 엄청 작아지는(소멸) 방향이 생기고, 이게 gradient의 “poor conditioning”으로 바로 나타난다.

### 3.3. 전체 horizon에서 gradient 구조

iLQR/shooting에서 cost $J$ 의 gradient는 (간단히 쓰면)

$$
\frac{\partial J}{\partial u_i}
= \sum_{k\ge i} 
\frac{\partial \ell_k}{\partial x_k}
\frac{\partial x_k}{\partial u_i},
$$

여기서

$$
\frac{\partial x_k}{\partial u_i}
= \frac{\partial x_k}{\partial x_{k-1}}
 \frac{\partial x_{k-1}}{\partial x_{k-2}}
 \cdots
 \frac{\partial x_{i+1}}{\partial u_i}.
$$

즉, 각 step의 state-transition Jacobian

$$
A_k := \frac{\partial x_{k+1}}{\partial x_k}
$$

와

$$
B_k := \frac{\partial x_{k+1}}{\partial u_k}
$$

가 **곱으로 연쇄** 된다.

그런데 이 $A_k, B_k$ 는 위에서 본 것처럼

$$
A_k, B_k \sim -\left(\frac{\partial F}{\partial z_k}\right)^{-1}(\cdots)
$$

을 포함하고 있어서, contact mode 전환 근처에서 $\partial F/\partial z_k$ 가 거의 특이 → $A_k, B_k$ 의 condition이 굉장히 나빠짐 → horizon 전체에서 그 곱이 들어가므로 gradient가 어떤 방향은 거의 0, 어떤 방향은 말도 안 되게 커지는 **극단적인 스케일 불균형** 이 생김.

이게 텍스트에서 말하는

> shooting method can be *plagued by poorly conditioned gradients*

의 수학적인 의미야.

---

## 4\. 왜 특히 complementarity가 shooting을 더 힘들게 하나?

정리하면, 두 가지가 동시에 작용해서 그래:

1. **MPCC 고유의 degeneracy**
	- complementarity 때문에 활성 제약 Jacobian이 선형 종속 → LICQ 실패 → KKT Jacobian $\partial F/\partial z_k$ 가 거의 특이.
	- 이걸 매 timestep마다 풀어야 하고, 그 inverse가 dynamics의 미분에 그대로 들어간다.
2. **Shooting 구조 특유의 “곱으로 누적되는 민감도”**
	- $x_N$ 까지의 의존성은 $A_k$ 들의 곱으로 들어감.
	- 한 두 step만 ill-conditioned여도, 오차·스케일 문제가 지수적으로 증폭되거나 소멸한다.
	- 그래서 iLQR/backward pass에서 쓰는 $Q_x, Q_u, Q_{xx}, Q_{ux}, Q_{uu}$ 도 수치적으로 엄청 찌그러진 형태가 됨 (어떤 방향은 매우 flat, 어떤 방향은 극도로 steep).

반대로 direct collocation / transcription은

- 각 시간 step의 $(x_k, u_k, \lambda_k)$ 를 **모두 NLP의 결정변수** 로 올리고
- dynamics + complementarity를 그냥 큰 제약 집합으로 넣어서
- 한 번에 KKT 시스템
	$$
	\begin{bmatrix}
	H & J^\top\\
	J & 0
	\end{bmatrix}
	\Delta z = -\nabla \mathcal{L}
	$$
	을 푸는 구조라,
1. 여전히 MPCC라서 KKT는 나쁘지만,
2. transition Jacobian의 곱으로 condition이 *추가로* 악화되지는 않음,
3. 그리고 MPCC 전용 완화 기법, penalty/smoothing, active-set heuristic 등을 직접 걸 수 있어서 상대적으로 더 견딜 만해.

맨체스터 contact-implicit VI 계열 논문들에서도 shooting보다는 이런 direct transcription/VI 기반 collocation을 쓰는 이유가 바로 이 구조 때문이라고 볼 수 있어.

---

## 5\. 요약

- complementarity 기반 contact 모델 → MPCC → 활성 제약 Jacobian이 선형 종속 → step당 KKT Jacobian $\partial F/\partial z$ 가 거의 특이.
- shooting/iLQR에서는 dynamics가 implicit contact solve의 해로 정의되기 때문에, $(\partial F/\partial z)^{-1}$ 이 직접 $\partial x_{k+1}/\partial x_k, \partial x_{k+1}/\partial u_k$ 안에 들어간다.
- 이 ill-conditioned Jacobian이 horizon 전체에 걸쳐 곱으로 누적 → gradient가 어떤 방향은 거의 0, 어떤 방향은 매우 커지는 극도로 condition이 나쁜 상황 → “poorly conditioned gradients”.
- direct 방법은 여전히 힘들지만, 이런 곱 구조가 없고 MPCC용 기법을 직접 적용할 수 있어 비교적 더 안정적.

혹시 원하면, 아주 간단한 1D mass–ground contact toy 문제에 대해 실제로 $\partial x_{k+1}/\partial u_k$ 를 써보고, contact on/off에서 Jacobian이 어떻게 튀는지도 한 번 같이 계산해보자.

---

흠 MPCC는 일단 조금 뒤에 공부하고 일단 legged robot 특히 quadrupped leg dynamics를 이제부터 아주 자세히 공부할거야. 여태껏 나눴던 모든 대화들과 연관이 있겠지.

---

좋아, 이제 본격적으로 “다리 달린 놈(특히 quadruped)” 세계로 들어가는 거네 😄  
지금까지 했던 얘기들이 진짜 전부 연결돼 있어: contact, complementarity, centroidal vs whole-body, MPC, switching time… 다 다리에서 시작해서 다리로 끝나는 느낌이라 보면 돼.

내가 한 번 **공부 로드맵 + 어디서부터 시작할지** 를 정리해볼게.  
이제부터는 필요할 때마다 이 로드맵 중 한 조각씩 파 들어가면 된다.

---

## 0\. 큰 그림: 우리가 “leg dynamics”라고 부를 때 실제로 뭘 말하는 거냐

Quadruped “다리 dynamics”는 대충 이렇게 나눠서 볼 수 있어:

1. **단일 다리(single leg) 관점**
	- hip–thigh–calf–foot 3-DOF (A1 기준)
	- joint space ↔ foot Cartesian space (FK, IK, Jacobian)
	- joint torque ↔ foot force 매핑:  
		$\tau_i = J_i(q)^\top F_i$
2. **몸통 + 네 다리(whole body) 관점**
	- generalized coordinates $q = (q_{\text{base}}, q_{\text{joints}})$
	- generalized velocity $v$
	- whole-body dynamics:  
		$M(q)\dot v + h(q,v) = S^\top \tau + \sum_i J_{c,i}(q)^\top \lambda_i$
3. **contact 모드에 따른 분기**
	- stance leg: $\phi_i(q)=0,\; J_i(q) v = 0,\; \lambda_i \in$ friction cone
	- swing leg: $\lambda_i = 0$ , foot trajectory tracking (PD+IK)
4. **control layer**
	- Centroidal/SRBD MPC → desired GRF $\lambda_i$ , gait phase, foothold
	- Whole-body controller → $\lambda_i, q, v \mapsto \tau$ (QP, WBC, iLQR, etc)
	- Joint PD + feedforward torque → 실제 모터에 보내는 것

우리가 지금까지 본 Katayama–Ohtsuka 논문은 사실 **2·3·4번을 한 방에** 다루는 케이스(whole-body MPC + rigid contact + switching time).

---

## 1\. Step 1: 단일 다리 모델부터 깔끔하게 정복하기

### 1.1. kinematics: FK / IK / Jacobian

한 다리 $i$ 만 떼어놓고 보자 (예: A1의 front-left leg):

- joint vector:
	$$
	q_i = 
	\begin{bmatrix}
	q_{hip}\\ q_{thigh} \\ q_{calf}
	\end{bmatrix}\in\mathbb{R}^3
	$$
- foot position (body frame 기준):
	$$
	p_{f,i} = c_i(q_{\text{base}}, q_i)
	$$
	여기서 $c_i(\cdot)$ 는 forward kinematics.

Jacobian:

$$
J_i(q) = \frac{\partial p_{f,i}}{\partial q}
$$
- stance leg일 때:  
	foot velocity $\dot p_{f,i} = J_i(q) v = 0$ (no-slip contact 조건)
- swing leg일 때:  
	원하는 foot trajectory $p_{f,i}^{\text{ref}}(t)$ 잡고  
	$\dot p_{f,i}^{\text{ref}}(t)$ 을 만들어서  
	joint PD+IK로 쫓아감.

### 1.2. stance leg에서의 “힘→토크” 매핑

지금까지 많이 본 식:

$$
\tau_{\text{st},i} = -J_i(q)^\top \Gamma_i
$$

이걸 single leg 관점으로 보면 그냥:

- $\Gamma_i$ = 발이 지면에 주는 force (또는 wrench)
- $J_i^\top \Gamma_i$ = 이 force를 support 하기 위해 joint에 필요한 torque

그래서 SRBD MPC가 “CoM equilibrium + desired base motion”을 만족시키는 **발 힘 $\Gamma_i$** 를 찾아주면,  
각 stance leg controller는 **저 힘을 joint 토크로 바꿔주는 애** 가 되는 거지.

이 파트 먼저 확실하게 이해하고,  
직접 심플한 2-link leg 가지고

- $J(q)$ 계산
- 주어진 foot force $F$ 에 대해 $\tau = J^\top F$ 계산  
	해보면 나중에 whole-body 볼 때 훨씬 편함.

---

## 2\. Step 2: 네 다리 + 몸통: 일반화 좌표와 whole-body dynamics

### 2.1. generalized coordinates / velocities

Katayama 논문 표기랑 맞추면:

- $q \in \mathbb{R}^n$ :
	- base pose (floating base 6 DOF)
	- 12 joint angles (4 legs × 3 DOF)
- $v \in \mathbb{R}^n$ :  
	generalized velocity(기저 프레임에서 base twist + joint velocity)

상태:

$$
x = 
\begin{bmatrix}
q\\v
\end{bmatrix}
$$

입력:

- joint torque: $\tau \in \mathbb{R}^{m}$ (m=12)
- contact force: $\lambda \in\mathbb{R}^{n_\lambda}$ (각 foot마다 3D force면 4×3 = 12)

### 2.2. rigid body + contact dynamics

연속시간:

$$
M(q)\dot v + h(q,v) = S^\top \tau + J_c(q)^\top \lambda,
\qquad \dot q = v
$$

여기서

- $J_c$ 는 모든 contact leg의 Jacobian을 쌓은 것
- $S$ 는 “joint에만 torque가 들어간다”는 selection matrix

이걸 phase별로 contact mode $k$ 에 따라

$$
\dot x = f_k(x,\tau,\lambda)
$$

로 보고,  
impulse 있을 때는

$$
\begin{bmatrix}
\delta v \\ -\Lambda
\end{bmatrix}
=
\begin{bmatrix}
M & J_c^\top\\
J_c & 0
\end{bmatrix}^{-1}
\begin{bmatrix}
0 \\ -J_c v^-
\end{bmatrix}
$$

이렇게 jump dynamics.

앞으로 우리가 “leg dynamics”를 공부한다고 하면,  
사실 이 **whole-body + contact dynamics** 안에서

- 특정 다리의 $J_i, p_{f,i}$
- $\lambda_i$ 의 physical 제약
- 그걸 만족시키는 $\tau_i$

를 자세히 보는 작업이라고 보면 됨.

---

## 3\. Step 3: friction cone 제약을 leg 수준에서 해석하기

논문에서 friction cone는 contact force에 대한 inequality 제약:

예를 들어, 한 발 $i$ 에 대해

$$
\lambda_i = 
\begin{bmatrix}
\lambda_{x,i}\\ \lambda_{y,i}\\ \lambda_{z,i}
\end{bmatrix},
\quad
\begin{bmatrix}
\lambda_{x,i} + \frac{\mu}{\sqrt{2}}\lambda_{z,i}\\
- \lambda_{x,i} + \frac{\mu}{\sqrt{2}}\lambda_{z,i}\\
\lambda_{y,i} + \frac{\mu}{\sqrt{2}}\lambda_{z,i}\\
-\lambda_{y,i} + \frac{\mu}{\sqrt{2}}\lambda_{z,i}\\
\lambda_{z,i}
\end{bmatrix} \ge 0
$$

이 제약은:

- 직접적으로는 **입력 $\lambda_i$** 에 대한 제약 (MPC 관점에서 decision variable)
- 동시에, dynamics를 통해 $x$ 와 coupling되니까, “state-input mixed inequality”로도 볼 수 있음.

stance vs swing:

- **stance leg**: $\lambda_i$ 가 decision variable이고 friction cone 제약 impose
- **swing leg**: $\lambda_i = 0$ 강제 → friction cone 제약은 자동으로 만족 (그냥 안 씀)

이걸 single leg 관점에서 다시 보면:

- GRF가 너무 기울어지면 (tangential이 크면) 마찰 원뿔 밖 → 미끄러짐 발생
- 그래서 SRBD/Whole-body MPC에서 $\lambda_i$ 를 설계할 때 **friction cone 안** 에 있도록 QP/MPC에서 제약을 넣는 것.

그리고 $\lambda_i$ 가 정해지면,  
각 stance leg는

$$
\tau_{\text{st},i} = -J_i^\top \lambda_i
$$

로 joint torque를 구하고,  
joint limit 제약 $\tau_{\min}\le \tau \le \tau_{\max}$ 도 같이 걸어주지.

---

## 4\. Step 4: 우리가 앞으로 어떤 순서로 파면 좋은지

내가 제안하는 “진짜 디테일하게 파는 순서”는 대략 이거야:

1. **단일 planar leg (2 또는 3-DOF)**
	- Lagrangian으로 $M(q), h(q,\dot q)$ 손으로 유도
	- FK/IK, $J(q)$ 계산
	- 한 발이 지면에 붙었을 때 foot constraint  
		$\phi(q)=0, J(q)\dot q=0$ → constrained dynamics 유도
	- foot force $F$ vs joint torque $\tau$ 관계 explicit하게 계산
2. **두 다리 + 몸통 (2D biped toy)**
	- stance leg 하나일 때, 둘일 때, swing 전환할 때 dynamics가 어떻게 바뀌는지
	- support polygon, ZMP 등의 개념도 여기서 자연스럽게 나옴
3. **3D quadruped skeleton**
	- generalized coordinates 구성 (base + 4×3 joints)
	- contact 모드 (LF, RF, LH, RH stance/swing 조합)
	- 각 mode에서 constraint 개수 / contact Jacobian 차원 정리
4. **SRBD / centroidal dynamics ↔ whole-body dynamics 매핑**
	- CoM dynamics에서 GRF를 구하고 → $J_i^\top$ 로 joint torque까지 가는 pipeline
	- 지금까지 읽었던 SRBD MPC + τ\_st = -J^T Γ 가 정확히 어디 들어가는지
5. **그 다음에 MPCC / complementarity / CITO**
	- (나중에) 여기까지 leg dynamics 완전히 이해하고 나면,  
		contact implicit VI, complementarity, MPCC가 “뭘 더 얹는지”가 훨씬 명확해짐.

---

## 5\. 이제부터 어떻게 할까?

너가 말한 것처럼, 지금까지의 대화(whole-body MPC, STO, impulse dynamics, Baumgarte, friction cone, τ = J^T λ, SRBD…)는 전부 이 로드맵 안에 이미 들어와 있어.

내가 제안하기로는:

- **다음 단계로** 아주 간단한 **planar 2-link leg** 예제부터
	- Lagrange로 dynamics
	- foot position & Jacobian
	- stance에서 constrained dynamics
	- foot force → joint torque 매핑  
		를 실제로 식으로 끝까지 유도해보자.

원하면, 내가 바로 **예제용 2-link leg** 를 하나 잡아서

1. kinematics/FK
2. Jacobian
3. unconstrained dynamics
4. stance contact가 있을 때의 constrained dynamics  
	까지 step-by-step로 적어줄게.  
	(LaTeX 스타일로 정리해서, 나중에 너 노트에 그대로 가져다 쓸 수 있게.)

---

whole body dynamics에서 inverse dynamics, forward dynamics, inverse kinematics, forward kinematics 순으로 공부할거야. 일단 작은 질문 한가지만 물어보고 가자,. 다음은 어떤 논문의 일부야., 4.3.1 Virtual Model The feedback action which compensates for possible inaccurate execution and drift is created by a virtual spring and damper system as in \[32\]. The linear/rotational springs map an error in position/orientation into a force $\\mathbf{F}\_{v m}$ and torque $\\mathbf{T}\_{v m}$ acting on the robot body (Fig. 4.8) as: $$ \\begin{aligned} & \\mathbf{F}\_{v m}=\\mathbf{P}\_x\\left(\\mathbf{x}\_{\\text {com }}^{\\mathrm{d}}-\\mathbf{x}\_{\\text {com }}\\right)+\\mathbf{D}\_x\\left(\\dot{\\mathbf{x}}\_{\\text {com }}^{\\mathrm{d}}-\\dot{\\mathbf{x}}\_{\\text {com }}\\right) \\\\ & \\mathbf{T}\_{v m}=\\mathbf{P}\_\\theta e\\left(\\mathbf{R}\_{\\mathrm{b}}^{\\mathrm{d}} \\mathbf{R}\_{\\mathrm{b}}^{\\top}\\right)+\\mathbf{D}\_\\theta\\left(\\boldsymbol{\\omega}\_{\\mathrm{b}}^{\\mathrm{d}}-\\boldsymbol{\\omega}\_{\\mathrm{b}}\\right) \\end{aligned} $$ where the superscript d refers to the desired values dictated by the whole-body motion generator and non-superscript values describe the state of the robot as estimated by the on-board state estimator \[2\]. We define $e():. \\mathbb{R}^{3 \\times 3} \\rightarrow \\mathbb{R}^3$ as a mapping from a rotation matrix to the associated rotation vector \[7\], and $\\mathbf{P}\_{\\mathrm{x}}, \\mathbf{D}\_{\\mathrm{x}}, \\mathbf{P}\_\\theta, \\mathbf{D}\_\\theta \\in \\mathbb{R}^{3 \\times 3}$ as the positive-definite diagonal matrices of proportional and derivative gains, respectively. Expressing the body feedback action in terms of forces and moments allows us to give the virtual model gains a physical meaning of stiffness and damping and thus can be intuitively set and used. Since the inverse dynamics computation requires reference accelerations, we multiply the forces/moments (wrench) $\\mathcal{W}\_{v m}=\\left(\\mathbf{F}\_{v m}, \\mathbf{T}\_{v m}\\right)$ with the inverse of the composite rigid body inertia, $\\mathbf{I}\_{\\mathbf{c}}$, of the robot at its current configuration. Adding this body feedback acceleration to the desired body acceleration produced by the whole-body motion generator creates the 6D reference acceleration (linear/rotational) for the inverse dynamics computation as: $$ \\ddot{\\mathbf{x}}^{\\mathrm{ref}}=\\ddot{\\mathbf{x}}^{\\mathrm{d}}+\\mathrm{I}\_{\\mathrm{c}}^{-1} \\mathcal{W}\_{v \\mathrm{~m}}. $$ By combining a feedforward acceleration $\\ddot{\\mathbf{x}}^{\\mathrm{d}}$ with a body-feedback acceleration, we achieve accurate tracking while maintaining a compliant behavior. This is crucial for robots that physically interact with their environment, in real-world scenarios. 여기서 \\mathrm{I}\_{\\mathrm{c}}^{-1}\\mathcal{W}\_{v \\mathrm{~m}}가 \\ddot x \\dot w 를 말하는것 같은데, 보통 로켓 다이나믹스 할때 \\dot w = I^-1(T-w \\cross I w 이렇게 했던것 같은데 \\cross I w 이 텀은 왜 위 논문에서 없어?

---

좋은 포인트 콕 집었다 👍  
이 부분이 “가상모델 + whole-body inverse dynamics”에서 헷갈리기 딱 좋은 지점이야.

질문 요약하면:

> 여기서  
> $\ddot{\mathbf{x}}^{\text{ref}} = \ddot{\mathbf{x}}^{d} + I_c^{-1} \mathcal{W}_{vm}$  
> 에서 $I_c^{-1} \mathcal{W}_{vm}$ 이 결국 $[\,\ddot x; \dot\omega\,]$ 같은 건데,  
> 우리가 로켓 다이나믹스 쓸 때는 보통
> 
> $$
> \dot\omega = I^{-1}(T - \omega \times I\omega)
> $$
> 
> 였잖아?  
> 그럼 왜 여기선 $\omega \times I\omega$ 같은 항이 안 보이는 거냐?

---

## 1\. “진짜” 강체 회전방정식 vs 여기에서 쓰는 단순 맵핑

로켓(강체) 회전에 대한 **정확한** 식은:

$$
I \dot\omega + \omega \times (I\omega) = T
$$

⇒ 정리하면

$$
\dot\omega = I^{-1}\big(T - \omega \times (I\omega)\big)
$$

여기서

- $I$ : 관성 모멘트
- $T$ : 외부 토크
- $\omega \times(I\omega)$ : 코리올리/원심/자이로스코픽 항

이게 네가 기억하는 “로켓 방정식”이고,  
**이걸 풀어서 쓰면 항상 그 $\omega \times I\omega$ 항이 따라나와야 맞아.**

---

## 2\. spatial/centroidal 관점에서 보면

논문에서 쓰는 $I_c$ 는 **composite rigid body inertia** (CRBI)라서 6×6 짜리 spatial inertia야:

$$
\mathcal{W} =
\begin{bmatrix}
F\\T
\end{bmatrix},
\quad
\mathcal{a} =
\begin{bmatrix}
\ddot x\\ \dot\omega
\end{bmatrix}
$$

“정확한” 6D 강체 식은 Featherstone 식으로 쓰면:

$$
\mathcal{W} = I_c \mathcal{a} + \underbrace{\text{bias}(v)}_{\text{코리올리/원심/중력 등}}
$$

여기서 bias(v) 안에 정확히 네가 말한  
$\omega \times I\omega$ 같은 것들이 다 들어있어.

그러니까 **정확히 쓰려면**:

$$
\mathcal{a} = I_c^{-1}\big(\mathcal{W} - \text{bias}(v)\big)
$$

이 되어야지, 단순히 $I_c^{-1}\mathcal{W}$ 는 엄밀하게 말하면 “근사/선형화”야.

---

## 3\. 그럼 논문에서 왜 그냥 Ic−1WvmI\_c^{-1}\\mathcal{W}\_{vm}만 쓰냐?

핵심은:

> 이 식은 \*\*“새로 추가하는 작은 피드백 가속도”\*\*를 만들기 위한 **근사 맵핑** 이지,  
> 강체 다이나믹스를 완전히 대체하는 방정식이 아니야.

조금 더 구조를 뜯어보면:

1. **whole-body motion generator / inverse dynamics** 쪽에서 이미
	- $M(q)\dot v + h(q,v) = S^\top \tau + J_c^\top \lambda$  
		같은 **풀 다이나믹스** 를 사용함
	- 여기 $h(q,v)$ 안에 $\omega \times I\omega$ , 중력, 코리올리 다 들어감
2. 위에 나온 가상모델 부분은,
	- CoM 위치/자세 에러로부터 **가상 스프링/댐퍼 힘/토크** $\mathcal{W}_{vm}$ 를 만들고
	- 이걸 “추가적인 원하는 body 가속도”로 바꾸려고
		$$
		\ddot x^{\text{ref}} = \ddot x^d + I_c^{-1}\mathcal{W}_{vm}
		$$
		라고 한 것.

즉,

- $\ddot x^d$ 쪽에 이미 **비선형 동역학을 고려한 feedforward/nominal 가속도** 가 들어 있음  
	(trajectory generator + inverse dynamics가 책임)
- $\;I_c^{-1}\mathcal{W}_{vm}$ 는  
	“작은 body-level PD feedback”을 **질량/관성만 이용한 linear mapping으로 근사** 한 것

그래서 여기서 일부러  
$\omega \times I\omega$ 같은 bias 항을  
다시 넣어주지 않는 거야.

---

## 4\. 물리적으로 어떻게 이해하면 되냐

이걸 이렇게 이해하면 편하다:

- “지금 로봇이 어떤 베이스 속도 $\omega$ 로 잘 움직이고 있고,  
	그에 맞는 feedforward 가속도 $\ddot x^d$ 는 이미 whole-body inverse dynamics가 계산해놨어.”
- “여기에 **추가로** ‘조금 더 이렇게 가자’라는 가상 힘/토크 $\mathcal{W}_{vm}$ 를 걸어주고 싶다.”
- 이때,  
	“이 가상 힘이 만들어낼 **추가 가속도** 는 대략적으로  
	$\Delta \mathcal{a} \approx I_c^{-1}\mathcal{W}_{vm}$  
	라고 보면 되겠지?”  
	→ 작은 Δ이니까 gyroscopic 같은 2차 항은 무시(선형 근사).
- 그 결과:
	$$
	\ddot x^{\text{ref}} = \underbrace{\ddot x^d}_{\text{비선형 dynamics 책임}} + \underbrace{I_c^{-1}\mathcal{W}_{vm}}_{\text{작은 피드백}}
	$$

즉, $\omega \times I\omega$ 항은

- “\*\*진짜 dynamics 계산하는 쪽 (inverse dynamics, h(q,v))\*\*에서 이미 처리되고 있고,
- 가상모델이 만들어주는 **작은 추가 피드백 가속도** 는  
	관성만 보고선형적으로 매핑해서 쓰자”

라는 설계 철학이야.

---

## 5\. 네 로켓 식과 직접 비교해 보면

로켓 회전만 딱 떼어놓고 보면:

- full dynamics:
	$$
	I\dot\omega = T - \omega\times(I\omega)
	$$
- “추가로 작은 토크 ΔT를 더하면 Δ\\dot\\omega는?”  
	→ 선형화하면
	$$
	\Delta\dot\omega \approx I^{-1}\Delta T
	$$
	(기존 $\omega\times I\omega$ 는 “현재 운동”에 대해 이미 처리된 상태라고 보는 거지)

여기서

- $I_c^{-1}\mathcal{W}_{vm}$ 는 사실 이 $\Delta\dot\omega$ + $\Delta\ddot x$ 를 묶어서 쓴 것과 비슷한 위치.

---

## 6\. 요약 한 줄로 정리하면

> 논문의 $I_c^{-1}\mathcal{W}_{vm}$ 는 \*\*“가상 스프링/댐퍼가 만들어내는 추가 가속도를 관성만으로 선형근사해서 매핑한 것”\*\*이고,  
> $\omega \times I\omega$ 같은 비선형 관성(bias) 항은  
> **원래 inverse dynamics 쪽의 $h(q,v)$** 에서 이미 처리되거나,  
> 이 피드백 항에 대해서는 무시(작은 perturbation 가정)하고 있는 거라서 식에 따로 안 나타나는 거야.

---

다음에 inverse dynamics 제대로 들어갈 때,

- spatial form
- centroidal momentum dynamics
- $I_c$ 의 정확한 정의,
- bias forces $b(v) = v\times^*(I v)$

이렇게 한번 통째로 정리하면  
지금 질문이 아주 깔끔하게 한 방에 정리될 거야.

원하면, 다음 턴에 \*\*“centroidal 강체 6D dynamics + virtual wrench → acceleration”\*\*를  
공식적으로 한 번 유도해 줄게.

---

4.3.2 Floating- Base Inverse Dynamics The floating-base inverse dynamics algorithm calculates the joint torques required to execute the reference body accelerations. We can partition the dynamics equa-tion of the robot into the unactuated base coordinates $\\mathbf{q}\_b\\left(n\_b=6\\right.$ equations for our case) and the active joints' coordinates $\\mathbf{q}\_{\\mathrm{q}}\\left(\\mathrm{n}\_{\\mathrm{q}}=12\\right.$ equations), e.g. \[20\], as: $$ \\underbrace{\\mathbf{H}(\\mathbf{R}, \\mathbf{q})\\left\[\\begin{array}{c} \\ddot{\\mathbf{q}}\_{\\mathrm{b}} \\\\ \\ddot{\\mathbf{q}}\_{\\mathrm{q}} \\end{array}\\right\]+\\left\[\\begin{array}{c} \\mathbf{h}\_{\\mathrm{b}} \\\\ \\mathbf{h}\_{\\mathrm{q}} \\end{array}\\right\](\\mathbf{R}, \\mathbf{q}, \\omega, \\dot{\\mathbf{q}})}\_{\\mathbf{b}}=\\left\[\\begin{array}{c} \\mathbf{0} \\\\ \\tau \\end{array}\\right\]+\\left\[\\begin{array}{c} \\mathbf{J}\_{\\mathrm{cb}}^{\\top} \\\\ \\mathbf{J}\_{\\mathrm{cq}}^{\\top} \\end{array}\\right\] \\boldsymbol{\\lambda}, $$ where $\\mathbf{H}$ is the floating-base mass matrix, $\\mathbf{h}=\\left(\\mathbf{h}\_{\\mathbf{b}}, \\mathbf{h}\_{\\mathbf{q}}\\right)$ is the force vector that accounts for Coriolis, centrifugal, and gravitational forces, $\\boldsymbol{\\lambda}$ are the ground contact forces, and their corresponding Jacobian $\\mathbf{J}\_{\\mathbf{c}}=\\left\[\\mathbf{J}\_{\\mathbf{c b}} \\quad \\mathbf{J}\_{\\mathbf{c q}}\\right\]. \\boldsymbol{\\tau}$ is the vector that holds the inverse-dynamics torques that are calculated. The left hand term, $\\mathbf{b}=\\left(\\mathbf{b}\_{\\mathrm{b}}, \\mathbf{b}\_{\\mathrm{q}}\\right)$, can be computed efficiently using the Featherstone implementation of the Recursive Newton-Euler Algorithm (RNEA) \[17\]. Since the CoM acceleration $\\ddot{\\mathbf{x}}\_{\\text {com }}^{\\text {ref }}$ is defined in a frame aligned with the base frame but with the origin in the CoM, a translational coordinate transform ${ }\_{\\mathrm{b}} \\boldsymbol{X}\_{\\text {com }}$ is performed to get the 6D base spatial acceleration: $\\ddot{\\mathrm{q}}\_{\\mathrm{b}}={ }\_{\\mathrm{b}} \\mathbf{X}\_{\\mathrm{com}} \\ddot{\\mathrm{x}}^{\\mathrm{ref}}$, as in \[17\]. By partitioning the dynamics equation, as in (23), and given that the base is not actuated, we can directly compute, in a least-squares way, the vector of ground reaction forces $\\boldsymbol{\\lambda}$ from the first $\\mathrm{n}\_{\\mathrm{b}}$ equations, $\\boldsymbol{\\lambda}=\\mathbf{J}\_{\\mathrm{cb}}^{+} \\mathbf{b}\_{\\mathrm{b}}$, where ()$^{+}$denotes the Moore-Penrose generalized inverse. The last $n$ equations are used to produce the reference joint torques, $\\boldsymbol{\\tau}^{\\mathrm{id}}=\\mathbf{b}\_{\\mathrm{q}}-\\mathbf{J}\_{\\mathrm{cq}}^{\\mathrm{T}} \\boldsymbol{\\lambda}$. 질문 한가지 더 하자면 이 논문 snippet을 자세히 설명해주고, 왜 com과 base프레임이 다른지 알려줘

---

좋아, 이제 이 조각이랑 앞에서 본 virtual model 제어가 어떻게 이어지는지 딱 연결될 타이밍이네 😄  
질문 두 개:

1. 이 4.3.2 snippet이 수식적으로 무슨 의미냐
2. 왜 CoM 프레임이랑 base 프레임을 굳이 분리해서 쓰냐

하나씩 해볼게.

---

## 1\. Floating-base inverse dynamics 식 뜯어보기

논문 식:

$$
\underbrace{\mathbf{H}(\mathbf{R}, \mathbf{q})
\begin{bmatrix}
\ddot{\mathbf{q}}_{\mathrm{b}} \\
\ddot{\mathbf{q}}_{\mathrm{q}}
\end{bmatrix}
+
\begin{bmatrix}
\mathbf{h}_{\mathrm{b}} \\
\mathbf{h}_{\mathrm{q}}
\end{bmatrix}(\mathbf{R}, \mathbf{q}, \omega, \dot{\mathbf{q}})}_{\mathbf{b}}
=
\begin{bmatrix}
\mathbf{0} \\
\boldsymbol{\tau}
\end{bmatrix}
+
\begin{bmatrix}
\mathbf{J}_{\mathrm{cb}}^{\top} \\
\mathbf{J}_{\mathrm{cq}}^{\top}
\end{bmatrix}
\boldsymbol{\lambda}
$$

여기서:

- $\mathbf{q} = \begin{bmatrix} \mathbf{q}_b \\ \mathbf{q}_q \end{bmatrix}$
	- $\mathbf{q}_b \in \mathbb{R}^6$ : floating base (몸통) 위치+자세 (보통 6 DoF)
	- $\mathbf{q}_q \in \mathbb{R}^{12}$ : 12개 관절각 (4다리 × 3조인트)
- $\mathbf{H}(\mathbf{R},\mathbf{q})$ : full floating-base mass matrix (18×18)
- $\mathbf{h} = \begin{bmatrix} \mathbf{h}_b \\ \mathbf{h}_q \end{bmatrix}$ : 코리올리/원심/중력 등 bias term
- $\boldsymbol{\tau}$ : 관절 토크 (12×1)
- $\boldsymbol{\lambda}$ : 접촉 힘들 (모든 발의 GRF를 쌓은 벡터)
- $\mathbf{J}_c=[J_{cb}\; J_{cq}]$ : contact Jacobian (각 발 위치를 q에 대해 미분)

왼쪽을 $\mathbf{b}$ 라고 정의:

$$
\mathbf{b} =
\mathbf{H}
\begin{bmatrix}
\ddot{\mathbf{q}}_b \\ \ddot{\mathbf{q}}_q
\end{bmatrix}
+
\begin{bmatrix}
\mathbf{h}_b \\ \mathbf{h}_q
\end{bmatrix}
=
\begin{bmatrix}
\mathbf{b}_b \\ \mathbf{b}_q
\end{bmatrix}
$$

그리고 이 $\mathbf{b}$ 는 Featherstone의 RNEA로 효율적으로 계산 가능하다고 말하는 거야.  
(= q, q̇, q̈를 넣으면 “외력이 없다면 필요한 generalized force” 같은 걸 뽑아낼 수 있음)

이제 식을 두 블럭으로 나눠보면:

### (1) base 쪽 식 (비구동, unactuated)

$$
\mathbf{b}_b = 0 + J_{cb}^\top \lambda
\quad\Rightarrow\quad
\mathbf{b}_b = J_{cb}^\top \lambda
$$

여기서 base는 모터가 없으니까(떠 있는 몸통), $[0;\tau]$ 에서 위쪽 블럭은 0.

그래서 이걸 λ에 대해 풀면:

$$
\lambda = J_{cb}^{+} \mathbf{b}_b
$$
- $J_{cb} \in \mathbb{R}^{n_\lambda \times 6}$ : contact Jacobian의 base 부분
- $J_{cb}^+$ : Moore–Penrose 의사역행렬 → least-squares 의미의 해

즉, **“주어진 원하는 가속도(q̈\_b, q̈\_q)에 대해, base에 힘을 주는 것은 오직 접촉력뿐이니까, 그 접촉력 λ를 먼저 구하자”** 라는 단계.

### (2) joint 쪽 식 (구동, actuated)

$$
\mathbf{b}_q = \tau + J_{cq}^\top \lambda
\quad\Rightarrow\quad
\tau^{id} = \mathbf{b}_q - J_{cq}^\top \lambda
$$

그래서 순서:

1. 원하는 가속도 $(\ddot q_b, \ddot q_q)$ 를 알고 있다고 가정  
	(여기서 $\ddot q_b$ 는 CoM-기반 virtual model에서 온 ref acceleration + 변환)
2. 그걸로 RNEA → $\mathbf{b}_b, \mathbf{b}_q$ 계산
3. base 식으로부터 λ 계산: $\lambda = J_{cb}^+ b_b$
4. 그 λ를 joint 식에 넣어서 토크 계산: $\tau^{id} = b_q - J_{cq}^\top\lambda$

이게 “floating-base inverse dynamics”의 전형적인 구조야:

- unactuated DOF(베이스)는 접촉력이 책임
- actuated DOF(관절)는 모터 토크가 책임

---

## 2\. CoM 가속도 → base 가속도로 변환

논문의 다음 문장:

> Since the CoM acceleration $\ddot{\mathbf{x}}_{\text{com}}^{\text{ref}}$ is defined in a frame aligned with the base frame but with the origin in the CoM, a translational coordinate transform ${}_bX_{com}$ is performed to get the 6D base spatial acceleration:
> 
> $$
> \ddot{\mathbf{q}}_b = {}_b X_{com}\, \ddot{\mathbf{x}}^{ref}
> $$

여기서 중요한 포인트 2개:

1. $\ddot{\mathbf{x}}_{\text{com}}^{ref}$ 는 **CoM frame에서 정의된 6D spatial acceleration**  
	(위에서 virtual model이 CoM 위치/자세 에러로 만든 acceleration)
2. inverse dynamics는 base generalized acceleration $\ddot q_b$ 를 써야 함  
	→ base frame에서의 6D spatial acceleration으로 변환 필요

그래서 ${}_bX_{com}$ 이란 6×6 spatial transform을 사용:

- 프레임 orientation은 같고 (aligned)
- origin만 base ↔ CoM 사이에서 translational shift

spatial vector에서 이런 변환은:

$$
a_b = {}_bX_{com}\, a_{com}
$$

형태가 되고, 이걸 논문에선  
$\ddot q_b = {}_bX_{com}\ddot x^{ref}$ 로 쓴 것.

---

## 3\. “왜 CoM 프레임이랑 base 프레임이 다른가?”

이 질문이 핵심인데, 개념을 분리해서 보면:

### (1) base frame = 로봇 몸통에 붙은 편한 좌표계

- 보통 torso body의 어떤 고정된 점(예: 몸통 링크의 중심, 혹은 기계적으로 정의된 origin)에 붙어 있는 좌표계
- URDF / Pinocchio / RBDL 등에서 “floating base”라고 하는 그 좌표계
- 이 프레임은 **기구학적 정의** 에 가깝고, 모델링 관점에서 쓰기 편한 기준점

### (2) CoM frame = 질량중심에 붙은 좌표계

- origin이 **전 로봇 질량의 중심** 에 있음
- orientation은 보통 base와 동일하게 잡음 (논문도 “aligned with base frame”라고 명시)
- CoM 위치는 다리/몸/팔 등의 자세에 따라 계속 움직임 → time-varying

즉,

- base frame: “몸통에 박혀있는 좌표계” (모델에서 고정)
- CoM frame: “질량중심을 따라다니는 좌표계” (시간에 따라 이동)

그래서 \*\*위치(origin)\*\*는 다르고,  
**orientation** 은 같도록 맞춰놓는 게 보통이야.

---

### (3) 왜 굳이 CoM 프레임을 따로 쓰냐?

이 논문에서 virtual model control 전략을 다시 보면:

- feedback은 **CoM의 위치, 자세, 속도, 각속도** 에 대해 걸고 싶어함
- 그래서
	$$
	F_{vm} = P_x(x_{com}^d - x_{com}) + D_x(\dot x_{com}^d - \dot x_{com})
	$$
	 
	$$
	T_{vm} = P_\theta e(R_b^d R_b^\top) + D_\theta(\omega_b^d - \omega_b)
	$$
	같은 식으로 “몸의 중심(CoM)을 스프링/댐퍼에 연결한” 느낌으로 설계

이런 설계에서 자연스러운 건:

- **가상의 힘/토크를 CoM에 작용하는 wrench로 보는 것**  
	→ $\mathcal{W}_{vm} = (F_{vm}, T_{vm})$ at CoM

그 다음:

1. 이 CoM wrench를 $I_c^{-1}$ 로 곱해서 “추가 CoM 가속도”를 얻고  
	$\ddot x^{ref} = \ddot x^d + I_c^{-1} \mathcal{W}_{vm}$
2. 근데 inverse dynamics는 base generalized acceleration이 필요하니까  
	$\ddot q_b = {}_b X_{com}\ddot x^{ref}$ 로 변환

즉, CoM frame을 쓰는 이유는:

- 제어 관점:  
	“로봇 전신의 무게중심을 원하는 pose로 유지/이동시키고 싶다”  
	→ CoM 기준으로 PD 설계하는 게 직관적
- 동역학 계산 관점:  
	inverse dynamics는 floating base + joints 형태의 일반화 좌표를 쓰므로  
	결국 base frame에서의 가속도가 필요  
	→ spatial transform으로 변환

그래서 두 프레임이 **역할이 다르기 때문에 분리** 해서 쓰는 거고,  
수학적으로는 6×6 transform ${}_b X_{com}$ 하나로 서로 왕복할 수 있게 만들어둔 거야.

---

## 4\. 전체 흐름을 한 줄로 요약하면

1. Whole-body motion generator + virtual model →  
	CoM 기준의 원하는 6D 가속도 $\ddot x^{ref}$ 생성
2. 그걸 base frame으로 변환: $\ddot q_b = {}_bX_{com}\ddot x^{ref}$
3. joint 쪽 원하는 가속도 $\ddot q_q$ 도 별도로 가지고 있음 (WB 모션 생성기)
4. $(\ddot q_b,\ddot q_q)$ 를 넣고 RNEA로 $\mathbf{b}_b,\mathbf{b}_q$ 계산
5. base 식으로 λ 구함: $\lambda = J_{cb}^+ b_b$
6. joint 식으로 τ 구함: $\tau^{id} = b_q - J_{cq}^\top \lambda$

이게 “floating-base inverse dynamics + CoM 기반 virtual model control”의 전체 pipeline이라고 보면 돼.

---

원하면 다음엔:

- 이걸 **spatial vector notation** 으로 한 번 정리해서  
	$I_c$ , $X_b^{com}$ , $v\times^\*$ 같은 연산까지 포함해서 써볼까?  
	그렇게 하면 아까 로켓식 $\dot\omega = I^{-1}(T - \omega \times I\omega)$ 랑  
	완전히 같은 구조라는 게 더 잘 보일 거야.

---

원하는 가속도 ( 𝑞 ¨ 𝑏, 𝑞 ¨ 𝑞 ) ( q ¨ b, q ¨ q )를 알고 있다고 가정 (여기서 𝑞 ¨ 𝑏 q ¨ b 는 CoM-기반 virtual model에서 온 ref acceleration + 변환) 그걸로 RNEA → 𝑏 𝑏, 𝑏 𝑞 b b,b q 계산 base 식으로부터 λ 계산: 𝜆 = 𝐽 𝑐 𝑏 + 𝑏 𝑏 λ=J cb + b b 그 λ를 joint 식에 넣어서 토크 계산: 𝜏 𝑖 𝑑 = 𝑏 𝑞 − 𝐽 𝑐 𝑞 ⊤ 𝜆 τ id =b q −J cq ⊤ λ \_\_\_\_\_\_\_\_ 이게 잘 이해 안되.. inverse dynamics는 joint 2dot 이 있을때 토크를 구하는건데 지금은 joint 2dot 말고 \\ddot x\_{com} 만 있을때 inverse dyanamics based control 을한다고 하는데... 그리고 도대체 RENA는 또 뭐야?(아래 섹션 A는 논문이야) \_\_\_ where $\\mathbf{R}\_b \\in \\mathbb{R}^{3 \\times 3}$ is a coordinate rotation matrix representing the orientation of the base w.r.t. the world frame and $\\omega\_b \\in \\mathbb{R}^3$ is the angular velocity of the base. A. Virtual Model The feedback action which compensates for inaccurate execution and drift can be imagined as virtual springs and dampers attached to the robot's trunk on one side and the desired body trajectory on the other \[17\]. Deviation between these causes the springs and dampers to produce virtual forces $\\mathbf{F}\_{v m}$ and torques $\\mathbf{T}\_{v m}$ on the body that "pull" the robot back into the desired state through $$ \\begin{aligned} & \\mathbf{F}\_{v m}=\\mathbf{P}\_x\\left(\\mathbf{x}\_{c o g}^d-\\mathbf{x}\_{c o g}\\right)+\\mathbf{D}\_x\\left(\\dot{\\mathbf{x}}\_{c o g}^d-\\dot{\\mathbf{x}}\_{c o g}\\right) \\\\ & \\mathbf{T}\_{v m}=\\mathbf{P}\_\\theta e\\left(\\mathbf{R}\_b^d \\mathbf{R}\_b^{\\top}\\right)+\\mathbf{D}\_\\theta\\left(\\boldsymbol{\\omega}\_b^d-\\boldsymbol{\\omega}\_b\\right), \\end{aligned} $$ where the superscript $d$ refers to the desired values, planned by the whole-body motion generator and non-superscript values describe the state of the robot as estimated by the on-board state estimator. Respectively, $e():. \\mathbb{R}^{3 \\times 3} \\rightarrow \\mathbb{R}^3$ is a mapping from a rotation matrix to the associated rotation vector \[18\]. $\\mathbf{P}\_x, \\mathbf{D}\_x, \\mathbf{P}\_\\theta, \\mathbf{D}\_\\theta \\in \\mathbb{R}^{3 \\times 3}$ are positive-definite diagonal matrices of proportional and derivative gains, respectively. Expressing the body feedback action in terms of forces and moments allows us give the virtual model gains a physical meaning of stiffness and damping and thus can be intuitively set and used. Since the inverse dynamics computation requires reference accelerations, we multiply the forces/moments (wrench) $\\mathcal{W}\_{v m}=\\left(\\mathbf{F}\_{v m}, \\mathbf{T}\_{v m}\\right)$ with the inverse of the composite rigid body inertia $\\mathbf{I}\_c$ of the robot at its current configuration. Adding this body feedback acceleration to the desired body acceleration produced by the whole-body motion generator creates the 6D reference acceleration (linear and rotational) for the inverse dynamics computation as: $$ \\ddot{\\mathrm{x}}^{r e f}=\\ddot{\\mathrm{x}}^d+I\_c^{-1} \\mathcal{W}\_{v m}. $$ By combining a feedforward acceleration $\\ddot{\\mathrm{x}}^d$ with a bodyfeedback acceleration, we achieve accurate tracking while maintaining a compliant behaviour. B. Floating Base Inverse Dynamics The floating base inverse dynamics algorithm calculates the joint torques required to execute the reference body accelerations. We can partition \[19\] the dynamics equation of the robot into the unactuated base coordinates $q\_b \\in \\mathbb{R}^6$ and the active joints' $q \\in \\mathbb{R}^{12}$ as $$ \\underbrace{\\mathbf{M}(\\mathbf{R}, \\mathbf{q})\\left\[\\begin{array}{c} \\ddot{\\mathbf{q}}\_b \\\\ \\ddot{\\mathbf{q}} \\end{array}\\right\]+\\left\[\\begin{array}{c} \\mathbf{h}\_b \\\\ \\mathbf{h}\_q \\end{array}\\right\](\\mathbf{R}, \\mathbf{q}, \\boldsymbol{\\omega}, \\dot{\\mathbf{q}})}\_{\\mathbf{b}}=\\left\[\\begin{array}{c} \\mathbf{0} \\\\ \\boldsymbol{\\tau} \\end{array}\\right\]+\\left\[\\begin{array}{c} \\mathbf{J}\_{c b}^T \\\\ \\mathbf{J}\_{c q}^T \\end{array}\\right\] \\boldsymbol{\\lambda}, $$ where $\\mathbf{M}$ is the floating base mass matrix, $\\mathbf{h}=\\left(\\mathbf{h}\_b, \\mathbf{h}\_q\\right)$ is the force vector that accounts for Coriolis, centrifugal, and gravitational forces, $\\boldsymbol{\\lambda}$ are the ground contact forces, and their corresponding Jacobian $\\mathbf{J}\_c=\\left\[\\begin{array}{ll}\\mathbf{J}\_{c b} & \\mathbf{J}\_{c q}\\end{array}\\right\]$ and $\\boldsymbol{\\tau}$ are the torques that we wish to calculate. The left hand term $\\mathbf{b}=\\left(\\mathbf{b}\_b, \\mathbf{b}\_q\\right)$ can be computed efficiently using the Featherstone implementation of the Recursive Newton-Euler Algorithm (RNEA) \[20\]. Since the CoG acceleration $\\ddot{\\mathrm{x}}\_{\\text {cog }}^{\\text {ref }}$ is defined in a frame aligned with the base frame but with the origin in the CoG, we perform a translational coordinate transform ${ }\_b \\mathbf{X}\_{\\text {cog }}$ to get the 6D base spatial acceleration: $\\ddot{\\mathbf{q}}\_b={ }\_b \\mathbf{X}\_{\\text {cog }} \\ddot{\\mathbf{x}}^{\\text {ref }}$ as in \[20\]. By partitioning the dynamics equation as in (11) and given that the base is not actuated, we can directly compute, in a least-squares way, the vector of ground reaction forces $\\boldsymbol{\\lambda}$ from the first $n\_b$ equations, $\\boldsymbol{\\lambda}=\\mathbf{J}\_{c b}^{+} \\mathbf{b}\_b$, where ()$^{+}$denotes the Moore-Penrose generalized inverse. We then use the last $n$ equations to produce the reference joint torques, $\\tau^{i d}= \\mathbf{b}\_q-\\mathbf{J}\_{c q}^T \\boldsymbol{\\lambda}$. VI. Experimental Results This section describes the experiments conducted to validate the effectiveness and quantify the performance of our framework. A. Experimental Setup We use the hydraulically-actuated quadruped robot HyQ in our experiments. HyQ weighs approximately 90 kg, is fullytorque controlled and equipped with precision joint encoders, a depth camera (Asus Xtion) and an Inertial Measurement Unit (MicroStrain). We perform on-board state estimation and do not make use of any external state measuring system, e.g. a marker-based tracking system. All computations are done on-board, using a PC104 stack for the real-time critical part of the framework, and a commodity $\\mathrm{i} 7 / 2.8 \\mathrm{GHz}$ PC for perception and planning. The first experiment starts with flat, obstacle-free terrain. After the robot has planned initial footsteps, a pallet is placed into the terrain. In the next experiments the robot must climb one and two pallets of dimensions $1.2 \\mathrm{~m} \\times 0.8 \\mathrm{~m} \\times 0.15 \\mathrm{~m}$. The height of one pallet is equal to $20 \\%$ of the leg length. Furthermore we show that the robot traverses a gap of 35 cm, which is approximately half the robot's body length. The final experiment consist of two pallets connected by a sparse path of stepping stones. The pallets are 1.2 m apart and the stepping stones lie 0.08 m lower than the pallets. For each experiment, we specify the ( $x, y, \\theta$ ) goal state. The footstep planner finds a sequence of footsteps of an arbitrary order, which the controller then executes dynamically. We validate the performance of our framework in 4 scenarios as seen in Fig. 7 and compare it to our previously achieved results (Table I) on the same benchmark tasks. Additionally, the reader is strongly encouraged to view the accompanying video ${ }^2$ as it provides the most intuitive way to demonstrate the performance of our framework. B. Results and Discussion 1) Perception and (re-)planning: Efficient occupancy grid-based mapping and focusing our computations to an area of interest around the robot body greatly increase computation speed. This allows us to incrementally build a model of the environment and update the terrain cost map at a frequency of 2 Hz. Using the action based search ${ }^2$ http://youtu.be/MF-qxA\_syZg

---

좋은 포인트 딱 짚었어.  
정리하면 네가 헷갈리는 건:

1. “inverse dynamics는 보통 $\ddot q$ (joint acc) → $\tau$ 인데, 여기서는 $\ddot x_{\text{cog}}^{ref}$ 만 가지고 한다고 써놓은 것처럼 보인다”
2. “RNEA가 도대체 뭔 알고리즘이냐”

둘 다 차분히 풀어볼게.

---

## 1\. 여기서 진짜로 알고 있는 건 뭐냐? (x¨cogref\\ddot x\_{\\text{cog}}^{ref}만 있는 게 아님)

논문 구조를 다시 보면:

- **A. Virtual Model**:  
	CoG(=CoM) 기준으로 virtual spring–damper 만들고  
	→ 가상의 wrench $\mathcal W_{vm} = (F_{vm}, T_{vm})$ 생성  
	→ composite inertia $I_c^{-1}$ 곱해서 **CoG 기준 6D 가속도 보정** 얻음
	$$
	\ddot x^{ref} = \ddot x^d + I_c^{-1}\mathcal W_{vm}
	$$
- **B. Floating Base Inverse Dynamics**:  
	“reference body accelerations” = 방금 만든 $\ddot x_{\text{cog}}^{ref}$ 을 사용해서 base 쪽 가속도 $\ddot q_b$ 를 만들고, 그걸 포함한 전체 $(\ddot q_b, \ddot q)$ 을 가지고 inverse dynamics.

여기서 중요한 거:

> 논문이 “inverse dynamics computation requires reference accelerations” 라고 했지,  
> “joint 쪽 가속도는 전혀 모른다” 라고 한 적은 없음.

실제로는:

- base 쪽: $\ddot q_b$ 는 $\ddot x_{\text{cog}}^{ref}$ 로부터 만들어짐
	$$
	\ddot q_b = {}_b X_{\text{cog}}\, \ddot x^{ref}
	$$
- joint 쪽: $\ddot q$ 는 **whole-body motion generator** 가 이미 계획해 둔 값
	- swing leg trajectory (cubic spline)에서 나온 발 궤적 → IK → joint angle, vel, acc
	- stance leg는 접촉 조건 만족시키면서 몸통을 지지하는 방향으로 조인트 공간 ref를 생성
	- 이 논문 snippet에서는 그 부분을 생략하고 “모션 제너레이터가 둔 desired trajectory”라고 뭉뚱그려 부른 것뿐이야.

그래서 inverse dynamics에 들어가는 generalized acceleration은 실제로:

$$
\ddot q =
\begin{bmatrix}
\ddot q_b \\[3pt]
\ddot q
\end{bmatrix}
=
\begin{bmatrix}
{}_b X_{\text{cog}} \ddot x^{ref} \\[3pt]
\ddot q^{\text{WB-gen}}
\end{bmatrix}
$$

이 상태에서 RNEA에 $(q, \dot q, \ddot q)$ 를 집어넣어서 $\mathbf b = M(q)\ddot q + h(q,\dot q)$ 를 계산하는 거고,  
그 다음이 $\lambda, \tau$ 계산 단계야.

즉,  
**이 프레임워크는 “CoG 가속도만 있는 inverse dynamics”가 아니라,  
CoG 기반의 base 가속도 + WB 모션제너레이터가 주는 joint 가속도**  
→ 전체 $\ddot q$ 로 inverse dynamics 하는 구조야.

---

## 2\. 왜 bb,bq\\mathbf{b}\_b, \\mathbf{b}\_q → λ\\lambda → τ\\tau 순서인지

식 다시 보자:

$$
M(\mathbf R,\mathbf q)
\begin{bmatrix}
\ddot q_b\\
\ddot q
\end{bmatrix}
+
\begin{bmatrix}
h_b\\
h_q
\end{bmatrix}
=
\begin{bmatrix}
0\\
\tau
\end{bmatrix}
+
\begin{bmatrix}
J_{cb}^\top\\
J_{cq}^\top
\end{bmatrix}\lambda
$$

왼쪽을 $\mathbf b$ 라 두면:

$$
\mathbf b =
\begin{bmatrix}
b_b\\
b_q
\end{bmatrix}
=
M \ddot q + h
$$

이제 블럭별로 나누면:

1. **base 방정식 (unactuated)**
	$$
	b_b = J_{cb}^\top \lambda
	$$
	여기에는 $\tau$ 없음 (base는 모터가 없으니까).
	이걸 $\lambda$ 에 대해 풀면
	$$
	\lambda = J_{cb}^{+} b_b
	$$
	→ contact force는 “base 가속도를 만들어내기 위해 꼭 필요한” 값으로 결정.
2. **joint 방정식 (actuated)**
	$$
	b_q = \tau + J_{cq}^\top \lambda
	$$
	따라서
	$$
	\tau^{id} = b_q - J_{cq}^\top \lambda
	$$

정리하면:

- 먼저 “원하는 base + joint 가속도”에 해당하는 generalized force $b$ 를 RNEA로 계산
- base 식에서 contact force $\lambda$ 를 구함 (base는 접촉 힘으로만 가속도를 얻으니까)
- joint 식에서 torques $\tau$ 를 구함

이게 floating-base inverse dynamics에서 매우 전형적인 패턴이야.

---

## 3\. “RNEA가 도대체 뭐냐” (Recursive Newton–Euler Algorithm)

RNEA = **Recursive Newton–Euler Algorithm**  
→ 주어진 $(q,\dot q,\ddot q)$ 에 대해 **필요한 generalized force(= $\tau$ )를 계산하는 알고리즘** 이야.

단일 링크에서의 inverse dynamics를 생각해보면:

$$
\tau = I\ddot\theta + C(\theta,\dot\theta) + g(\theta)
$$

이걸 n-링크 로봇에 일반화한 게

$$
\tau = M(q)\ddot q + C(q,\dot q) + g(q)
$$

인데, 이걸 **직접** $M,C,g$ 만들어서 곱셈하면 $O(n^3)$ 같은 비용이 들 수 있어서 비효율적.  
RNEA는 이걸 **트리 구조를 이용한 재귀 알고리즘** 으로 $O(n)$ 에 계산해 줌.

구조:

1. **Forward pass** (root→말단):
	- 각 링크의 속도 $v_i$ , 가속도 $a_i$ 계산
2. **Backward pass** (말단→root):
	- 각 링크에 필요한 공간력 $f_i$ 계산
	- 거기서 joint torque $\tau_i = S_i^\top f_i$ 추출

여기 논문에서는 “RNEA로 $\mathbf b = M\ddot q + h$ 계산 가능하다”라고 쓰는데,  
실제로는:

- 주어진 $(q,\dot q,\ddot q)$ 로 RNEA를 돌리면, 외력이 0이라고 가정했을 때 필요한 generalized force를 리턴
- 거기에 contact force를 별도로 고려하면  
	$M\ddot q + h = S^\top \tau + J^\top \lambda$ 꼴을 맞출 수 있음

그래서 RNEA는 그냥 “빠른 inverse dynamics 계산기”라고 보면 돼.

참고로:

- RNEA: $(q,\dot q,\ddot q) \rightarrow \tau$ (inverse dynamics)
- ABA(Articulated-Body Algorithm): $(q,\dot q,\tau) \rightarrow \ddot q$ (forward dynamics)

---

## 4\. 다시 한 번 큰 그림으로 정리

이 논문/프레임워크에서 하는 일은:

1. **Whole-body motion generator**
	- CoG desired trajectory $(x_{cog}^d,\dot x_{cog}^d,\ddot x_{cog}^d)$
	- 각 다리 swing/stance에 따른 joint trajectory $(q^d, \dot q^d, \ddot q^d)$ 생성
2. **Virtual model feedback**
	- 현재 상태와 desired를 비교해서 “부족한 부분”을 virtual wrench $\mathcal W_{vm}$ 로 보정
	- $I_c^{-1}$ 로 가속도로 바꿔 $\ddot x^{ref} = \ddot x^d + I_c^{-1}\mathcal W_{vm}$
3. **CoG 기준 가속도 → base generalized acceleration**
	- spatial transform: $\ddot q_b = {}_b X_{cog} \ddot x^{ref}$
4. **joint 가속도**
	- 그대로 모션 제너레이터에서 온 $\ddot q^d$ 사용 (또는 조인트 PD로 생성)
5. **RNEA**
	- $q, \dot q, \ddot q = [\ddot q_b; \ddot q]$ 넣어서 $b = M\ddot q + h$ 계산
	- $b_b, b_q$ 로 분해
6. **contact force & torque 분리**
	- base 방정식: $b_b = J_{cb}^\top \lambda \Rightarrow \lambda = J_{cb}^+ b_b$
	- joint 방정식: $b_q = \tau + J_{cq}^\top \lambda \Rightarrow \tau^{id} = b_q - J_{cq}^\top \lambda$

그래서 **inverse dynamics based control** 이라는 말은  
“가속도 레퍼런스를 만들어서(virtual model + 모션 제너레이터),  
그걸 inverse dynamics로 토크로 변환한다”는 의미지,  
“joint 가속도 없이 CoM 가속도만 가지고 토크를 만든다”는 의미가 아니야.

---

혹시 다음 단계로:

- “그럼 swing leg 쪽 joint 가속도는 구체적으로 어디서 나오는지”
- “이 프레임워크를 MPC / WB-optimization 관점에서 다시 쓰면 어떤 cost/constraint가 되는지”

이런 걸 whole-body dynamics 관점에서 한 번 더 formal하게 OCP 형태로 써볼까?

---

1\. 일단 RENA, ABA에 대해( 특히 legged robot 같은 floating base에서) 마스터 하고 싶어. 2. 그리고 이 RENA가 논문에서 말하는 b를 계산하는데 어떻게 쓰였는지 다시 구체적으로 알고싶어

---

좋아, 이제 본격적으로 **RNEA / ABA** 한 번 정리해서 머릿속에 “단단한 그림”을 만들자.  
질문 2번(논문에서 $b$ 가 어떻게 나오는지)도 그 안에서 같이 설명할게.

---

## 0\. 용어 먼저 정리: RNEA vs ABA

- **RNEA (Recursive Newton–Euler Algorithm)**  
	→ *Inverse dynamics* 알고리즘  
	→ 입력: $(q,\dot q,\ddot q,\text{외력})$  
	→ 출력: generalized force (보통 joint torque $\tau$ , floating-base면 base 6축 힘/모멘트 포함)
- **ABA (Articulated–Body Algorithm)**  
	→ *Forward dynamics* 알고리즘  
	→ 입력: $(q,\dot q,\tau,\text{외력})$  
	→ 출력: $\ddot q$

둘 다 Featherstone spatial vector 포멀리즘으로 구현되는,  
**트리 구조 로봇에 대해 $O(n)$** 시간에 동역학 계산하는 알고리즘이야.  
floating-base (legged)도 “base를 6자유도 joint”로 보면 똑같은 틀 안에 들어간다.

---

## 1\. Floating-base 동역학의 형태부터 다시

논문 형태 (조금 일반화해서 쓰면):

$$
M(q)
\begin{bmatrix}
\ddot q_b\\[3pt]
\ddot q
\end{bmatrix}
+
\begin{bmatrix}
h_b\\[3pt]
h_q
\end{bmatrix}
=
\underbrace{
\begin{bmatrix}
0\\[3pt]
\tau
\end{bmatrix}
}_{\text{actuation}}
+
\underbrace{
\begin{bmatrix}
J_{cb}^\top\\[3pt]
J_{cq}^\top
\end{bmatrix}\lambda}_{\text{contact}}
$$

여기서

- $q_b \in \mathbb R^6$ : floating base pose (보통 6자유도 generalized coordinates)
- $q \in \mathbb R^n$ : joint angles
- $M(q)$ : 전체 generalized inertia (size $(6+n)\times(6+n)$ )
- $h(q,\dot q)$ : Coriolis + 중력 + 기타 nonlinear term
- $\lambda$ : contact wrench (stance 발들의 GRF 모아놓은 것)
- $J_c$ : contact Jacobian (각 contact frame의 속도를 generalized 속도에 매핑)

이걸 compact하게 쓰면:

$$
M(q)\ddot q + h(q,\dot q) = S^\top \tau + J_c(q)^\top \lambda,
$$

여기서

- $q = [q_b; q]$ ,
- selection matrix $S \in \mathbb R^{n\times (6+n)}$ 는
	$$
	S = [\,0_{n\times 6}\;\ I_{n\times n}\,]
	$$
	라서 $S^\top \tau = [0; \tau]$ .

---

## 2\. RNEA (inverse dynamics): 핵심 아이디어

**기본 개념:**

> “기구학적으로 알고 있는 $(q,\dot q,\ddot q)$ 를 만족시키려면 각 링크에 어떤 힘/모멘트가 필요하냐?”

이걸 트리 구조를 따라 **forward / backward pass** 로 계산하는 게 RNEA.

### 2.1 Spatial form 개념 (아주 간단 버전)

각 link $i$ 에 대해:

- $X_{i\leftarrow p(i)}$ : 부모 → 자식 변환 (spatial transform)
- $S_i$ : joint motion subspace (예: revolute joint면 회전축만 1, 나머지 0인 6×1 벡터)
- $v_i, a_i$ : link $i$ 의 spatial velocity, acceleration
- $I_i$ : link $i$ 의 spatial inertia
- $f_i$ : link $i$ 에 작용하는 내부힘(부모 쪽으로 전달되는 힘)
- $\tau_i = S_i^\top f_i$ : joint generalized force

**Forward pass** (root→leaf):

- base(=floating base)에서 시작해서:
	$$
	v_i = X_{i\leftarrow p(i)} v_{p(i)} + S_i \dot q_i
	$$
	 
	$$
	a_i = X_{i\leftarrow p(i)} a_{p(i)} + S_i \ddot q_i + v_i \times (S_i \dot q_i)
	$$
	(여기서 $\times$ 는 spatial cross product)

**Backward pass** (leaf→root):

- 외력 $f_i^{ext}$ 가 있으면 포함해서:
	$$
	f_i = I_i a_i + v_i \times^* (I_i v_i) - f_i^{ext} + \sum_{j\in\text{children}(i)} X_{j\leftarrow i}^\* f_j,
	$$
- 그다음 joint generalized force:
	$$
	\tau_i = S_i^\top f_i
	$$

이 전체를 실행하면:

> 결과적으로 $\tau = M(q)\ddot q + h(q,\dot q) - J^\top f_{ext}$ 형태의 generalized force를 얻는다.

즉,  
**외력 $f_{ext} = 0$ 로 RNEA를 돌리면**  
그냥

$$
\tau = M(q)\ddot q + h(q,\dot q)
$$

를 얻는 셈이야.

### 2.2 Floating-base에서의 RNEA

floating base도 “joint” 하나로 본다고 생각하면 간단해진다:

- base에 해당하는 “joint DOF” 6개가 있고(자유도 6),
- 그 아래로 4개의 다리, 각 다리에 joint 3개씩 → 총 DOF 18 (= 6+12).

RNEA를 이 트리에 대해 돌리면 generalized force 벡터가

$$
\tau^{(RNEA)} =
\begin{bmatrix}
b_b\\
b_q
\end{bmatrix}
\in \mathbb R^{6+n}
$$

처럼 나오는데, 논문에서 이걸 $\mathbf b = (b_b, b_q)$ 라고 이름 붙인 거야.

- 첫 6개 ( $b_b$ ): base에 필요한 generalized force
- 나머지 $n$ 개 ( $b_q$ ): 각 joint에 필요한 generalized force

\*\*논문에서 말하는 “b는 RNEA로 계산”\*\*은 정확히 이거다:

> $$
> \mathbf b =
> \begin{bmatrix}
> b_b\\
> b_q
> \end{bmatrix}
> := M(q)\ddot q + h(q,\dot q)
> $$
> 
> 를 RNEA(f\_ext=0)로 효율적으로 계산한다.

---

## 3\. 논문에서 RNEA → bb 계산이 정확히 어떻게 쓰였는지

문장 그대로 다시 보면:

> “The left hand term $\mathbf b = (b_b, b_q)$ can be computed efficiently using the Featherstone implementation of the RNEA.”

왼쪽 항:

$$
\underbrace{\mathbf{M}(\mathbf{R}, \mathbf{q})\begin{bmatrix}
\ddot{\mathbf{q}}_b \\
\ddot{\mathbf{q}}
\end{bmatrix}+
\begin{bmatrix}
\mathbf{h}_b \\
\mathbf{h}_q
\end{bmatrix}}_{\mathbf b}
=
\begin{bmatrix}
\mathbf{0} \\
\boldsymbol{\tau}
\end{bmatrix}+
\begin{bmatrix}
\mathbf{J}_{c b}^T \\
\mathbf{J}_{c q}^T
\end{bmatrix} \boldsymbol{\lambda}
$$

여기서

- 우리가 **이미 알고 있는 것**:
	- $q, \dot q$ : 현재 상태
	- $\ddot q_b$ : virtual model + CoG ref acceleration → base로 transform한 것
	- $\ddot q$ : whole-body motion generator가 만든 joint ref acceleration
- 이걸 가지고 RNEA(f\_ext=0)를 돌리면:
$$
\mathbf b = M(q)\ddot q + h(q,\dot q)
=
\begin{bmatrix}
b_b\\
b_q
\end{bmatrix}
$$

을 손쉽게 얻는다.  
그리고 이걸 contact + torque로 분해하는 단계가 다음:

1. base 방정식 (윗 6개):
	$$
	b_b = J_{cb}^\top \lambda
	$$
	따라서 **contact force** 는
	$$
	\lambda = J_{cb}^{+} b_b
	$$
	(Moore–Penrose pseudoinverse로 least-squares 해 찾음.)
2. joint 방정식 (아랫 $n$ 개):
	$$
	b_q = \tau + J_{cq}^\top \lambda
	$$
	→ joint torque는
	$$
	\tau^{id} = b_q - J_{cq}^\top \lambda
	$$

즉, 이 프레임워크에서 RNEA의 역할은:

- “전체 generalized acceleration ( $\ddot q_b, \ddot q$ )에 대해 필요한 total generalized force $\mathbf b$ 를 빠르게 계산”
- 그 후에 base equation으로 $\lambda$ 를 풀고,
- joint equation으로 $\tau$ 를 푸는 구조.

---

## 4\. ABA(Articulated–Body Algorithm)는 어디에 쓰이냐?

너가 앞으로 MPC / 시뮬레이션까지 포함해서 whole-body dynamics를 다룰 때 ABA도 반드시 마스터해야 할 알고리즘이야.

**ABA는 forward dynamics**:

> 주어진 $(q,\dot q, \tau, f_{ext})$ 에 대해 $\ddot q$ 를 계산.

일반적인 형태:

$$
M(q)\ddot q + h(q,\dot q) = S^\top \tau + J^\top \lambda
$$
- contact가 없거나 외력이 명확하면:
	- $\lambda$ 를 알고 있다고 치거나, 외력으로 집어넣고,
	- ABA로 $\ddot q$ 계산 (O(n))
- legged robot에서 stance contact를 **rigid holonomic constraint** 로 넣으면:
	- 보통은 아래 KKT 시스템을 풀어서 $\ddot q, \lambda$ 동시에 계산:
		$$
		\begin{bmatrix}
		M & -J^\top\\
		J & 0
		\end{bmatrix}
		\begin{bmatrix}
		\ddot q\\
		\lambda
		\end{bmatrix}
		=
		\begin{bmatrix}
		S^\top \tau - h\\
		-\dot J \dot q
		\end{bmatrix}
		$$
	- 이걸 직접 풀 수도 있고, “constrained ABA” 형태로 효율적으로 푸는 알고리즘도 있다.

정리하면:

- **RNEA**: $\ddot q$ 알 때 → $\tau$ 계산 (inverse dynamics / WB control에서 쓰기 좋음)
- **ABA**: $\tau$ 알 때 → $\ddot q$ 계산 (시뮬레이션 / forward rollout / MPC dynamics에 좋음)

---

## 5\. 앞으로 어떻게 공부하면 좋을지 (레그드 로봇 기준)

네가 말한 순서(whole body → IK/FD/ID)를 RNEA/ABA 관점에서 정리해보면:

1. **Fixed-base 1Dof/2DoF 예제로 RNEA/ABA 공식 derivation**
	- 단일 링크 펜듈럼에서
		- RNEA로 $\tau = I\ddot\theta + mgl\sin\theta$ 유도
		- ABA로 $\ddot\theta = (\tau - mgl\sin\theta)/I$ 유도
	- 이걸 spatial vector로 일반화.
2. **Floating-base 단일 링크 + 발 하나 (mini leg)**
	- base 6 dof + hip 1 dof 같은 초간단 legged model에서
	- RNEA로 $\mathbf b = [b_b; b_q]$ 계산 → $J_{cb},J_{cq}$ 로 $\lambda,\tau$ 구하는 것 직접 계산해보기.
3. **Quadruped full model**
	- Pinocchio / RBDL / crocoddyl example code 참고해서
	- RNEA와 ABA 함수를 직접 호출해 보는 실습:
		- RNEA(q,qd,qdd) → generalized force
		- ABA(q,qd,τ) → qdd
	- contact constraint를 추가해서 KKT system도 같이 만들어보기.

희망하면,

- “간단한 2-link floating-base leg”를 예제로 해서  
	실제로 $M(q), h(q,\dot q)$ 를 손으로 쓰고,  
	RNEA가 어떤 계산을 하는지 symbolic으로 한 번 따라가 보는 것도 해줄 수 있어.

---

요약하자면:

1. **RNEA** 는 주어진 $(q,\dot q,\ddot q)$ 에 대해  
	$\mathbf b = M\ddot q + h$ 를 O(n)으로 계산해주는 inverse dynamics 알고리즘이고,
2. 논문에서 말하는 $\mathbf b = (b_b, b_q)$ 는 바로 이 RNEA 결과(외력=0일 때)다.
3. floating-base legged robot에서는
	- base 식 $b_b = J_{cb}^\top \lambda$ 로 contact force,
	- joint 식 $b_q = \tau + J_{cq}^\top \lambda$ 로 joint torque를 구한다.
4. **ABA** 는 그 반대로 forward dynamics를 계산하는 알고리즘이라,  
	MPC나 시뮬레이션에서 상태전이 $x_{k+1} = f(x_k,u_k)$ 를 구현할 때 유용하다.

이제 원하면,

- 아주 작은 2-link floating-base 예제를 하나 잡고  
	**실제 수식 수준에서 RNEA 1단계씩 따라가는 노트** 도 만들어줄게.

---

그래 실제 수식 수준에서base 6 dof + hip 1 dof 같은 초간단 legged model의 RENA 및 ABA 계산과정을 직접 손으로 유도하는 노트 만들어서 공부해보자

---

좋아, 이제 진짜 **“손으로 따라갈 수 있는” RNEA/ABA 노트** 한 번 만들어보자.  
모델은 네가 말한 대로:

> **floating base 6 DOF + hip 1 DOF의 초간단 1-leg 로봇**

으로 잡고, 여기서:

- **RNEA**: $b = M(q)\ddot q + h(q,\dot q)$ 가 어떻게 나오는지
- **ABA**: $\ddot q = f_{\text{FD}}(q,\dot q,\tau, \lambda, f_{\text{ext}})$ 어떻게 나오는지

를 “알고리즘 레벨”에서 볼 거야.  
완전히 행렬 다 펴서 쓰기에는 엄청 길어지니까, **구조와 흐름** 을 파악하는 걸 목표로 할게.

---

## 0\. 모델 정의: 2-link rigid body (Base + Leg)

### 0.1 링크 구조

- 링크 0: **floating base** (몸통)
	- DOF: 6 (free-flyer: 3 회전 + 3 평행 이동)
- 링크 1: **leg link** (힙에서 나가는 1개의 링크)
	- DOF: 1 (revolute hip joint)

그래서 generalized 좌표:

$$
q = 
\begin{bmatrix}
q_b \\ q_h
\end{bmatrix}
\in \mathbb R^{7} \quad
(\, q_b \in \mathbb R^6, ~~ q_h \in \mathbb R\,),
$$

일반화 속도, 가속도:

$$
\dot q=
\begin{bmatrix}
\dot q_b \\ \dot q_h
\end{bmatrix},
\qquad
\ddot q=
\begin{bmatrix}
\ddot q_b \\ \ddot q_h
\end{bmatrix}.
$$

여기서 $q_b$ 는 사실 회전+위치라서, 실제 구현은 quaternion/SE(3) 내부적으로 쓰고 `spatial velocity` / `spatial acceleration` 을 쓴다고 보면 된다.

---

### 0.2 Spatial vector 포멀리즘 간단 리마인드

각 링크 $i$ 에 대해:

- spatial velocity $v_i \in \mathbb R^6$ : $\begin{bmatrix}\omega_i \\ v_{\text{lin},i}\end{bmatrix}$
- spatial acceleration $a_i \in \mathbb R^6$
- spatial inertia $I_i \in \mathbb R^{6\times 6}$
- spatial transform $X_{i\leftarrow p(i)} \in \mathbb R^{6\times 6}$ : 부모 → 자식 (속도, 가속도, 힘을 옮기는 변환)
- joint motion subspace $S_i \in \mathbb R^{6\times 1}$ : joint 축 표현
	- 예: pitch joint (y축 회전)
		$$
		S_1 = 
		\begin{bmatrix}
		0 \\ 1 \\ 0 \\ 0 \\ 0 \\ 0
		\end{bmatrix}
		$$

---

## 1\. RNEA: 이 모델에서 inverse dynamics 계산

### 1.1 RNEA의 general form

**Forward pass (root → leaf)**

루트(base) 0에 대해:

- $v_0, a_0$ 는 입력으로 간주 (floating base dynamics를 inverse dynamics로 쓸 때는 $\ddot q_b$ 를 알고 있거나, “일반화 힘” 계산용으로 임의로 넣기도 한다)
- 자식 링크 1에 대해:
	$$
	v_1 = X_{1\leftarrow 0} v_0 + S_1 \dot q_h
	$$
	 
	$$
	a_1 = X_{1\leftarrow 0} a_0 + S_1 \ddot q_h + v_1 \times (S_1 \dot q_h)
	$$

여기서 $v\times(\cdot)$ , $v\times^*(\cdot)$ 는 spatial cross product 연산.

**Backward pass (leaf → root)**

- 링크 1에서:
	$$
	f_1 = I_1 a_1 + v_1 \times^*(I_1 v_1) - f_1^{\text{ext}}
	$$
	 
	$$
	\tau_h = S_1^\top f_1
	$$
- 루트(base) 0에서:
	$$
	f_0 = I_0 a_0 + v_0 \times^*(I_0 v_0) - f_0^{\text{ext}} + X_{1\leftarrow 0}^\* f_1
	$$

여기서:

- $f_0$ = base에 작용하는 generalized force (6D wrench)
- $f_1$ = joint에 의해 전달되는 wrench

---

### 1.2 이걸 b=Mq¨+hb = M\\ddot q + h 형태로 보는 법

논문에서 RNEA 출력 $\mathbf b = (b_b, b_q)$ 는 사실상:

$$
\mathbf b =
\begin{bmatrix}
b_b \\ b_h
\end{bmatrix}
=
\begin{bmatrix}
f_0 \\ \tau_h
\end{bmatrix}
=
M(q)\ddot q + h(q,\dot q) - J^\top f_{\text{ext}}
$$

이야.  
외력이 없다고 하면 $J^\top f_{\text{ext}}=0$ 라서:

$$
\mathbf b = M(q)\ddot q + h(q,\dot q).
$$

이제 “수식 수준”으로 보기 위해, 외력=0, 그리고 $v_0, a_0$ 를 **generalized base 속도/가속도** 로 보면 된다.

---

### 1.3 Forward pass 상세 쓰기

1. Base(0):
- spatial velocity/accel을 generalized 속도/가속도에서 얻는다고 하자:
	$$
	v_0 = T_v(q_b)\dot q_b, \qquad a_0 = T_a(q_b,\dot q_b)\ddot q_b + \text{(nonlinear terms)}
	$$
	실제 구현은 Pinocchio/Featherstone이 알아서 한다고 보면 되고, 여기서는 그냥
	$$
	v_0, a_0 \text{ given}
	$$
	으로 두자.
1. Joint 1의 transform
- hip joint 위치에서 base→leg frame 변환: $X_{1\leftarrow 0}(q_h)$
	- $X$ 는 회전 $R(q_h)$ , 위치 $p(q_h)$ 로 구성된 6×6 spatial transform
	- 형태:
		$$
		X_{1\leftarrow 0} =
		\begin{bmatrix}
		R & 0\\
		p^\times R & R
		\end{bmatrix}
		$$
		(자세한 $R(q_h)$ 는 여기선 굳이 안 풀어도 됨)
1. 링크 1의 velocity:
$$
v_1 = X_{1\leftarrow 0} v_0 + S_1 \dot q_h
$$
1. 링크 1의 accel:
$$
a_1 = X_{1\leftarrow 0} a_0 + S_1 \ddot q_h + v_1 \times (S_1 \dot q_h)
$$

여기까지는 순수하게 kinematic propagation.

---

### 1.4 Backward pass 상세 쓰기

외력 없음: $f_1^{\text{ext}}=0$ , $f_0^{\text{ext}}=0$ 가정.

- 링크 1:
$$
f_1 = I_1 a_1 + v_1 \times^*(I_1 v_1)
$$
- 힙 joint torque:
$$
\tau_h = S_1^\top f_1
$$
- base:
$$
f_0 = I_0 a_0 + v_0 \times^*(I_0 v_0) + X_{1\leftarrow 0}^\* f_1
$$

따라서 generalized force 벡터는

$$
\mathbf b =
\begin{bmatrix}
b_b \\[3pt]
b_h
\end{bmatrix}
=
\begin{bmatrix}
f_0 \\[3pt]
\tau_h
\end{bmatrix}
=
M(q)\ddot q + h(q,\dot q).
$$

이게 바로 논문에서 “RNEA로 $b$ 계산”이라고 부르는 것의 **구체적인 의미** 야.

실제로 **$M$ 과 $h$ 를 얻고 싶다면**:

- $\ddot q$ 의 각 basis vector $e_i$ 에 대해,  
	$(q,\dot q,\ddot q = e_i)$ 를 RNEA에 넣고 $\mathbf b_i$ 를 구하면,  
	$\mathbf b_i$ 가 $M$ 의 i번째 column이 된다.
- 그리고 $\ddot q=0$ 로 넣고 얻는 $\mathbf b_0$ 가 $h$ (부호는 convention에 따라 조금 다를 수 있지만 보통 $h = \mathbf b$ when $\ddot q = 0$ )

이런 식으로 “RNEA를 $M$ 과 $h$ 의 implicit representation으로 쓴다”고 이해하면 된다.

---

## 2\. ABA: 같은 모델에 대해 forward dynamics

이제 반대로, **주어진 $(q,\dot q,\tau,\lambda,f_{\text{ext}})$ 에서 $\ddot q$ 를 구하는 ABA** 를 보자.

컨텍스트:

$$
M(q)\ddot q + h(q,\dot q) = S^\top \tau + J_c^\top \lambda + f_{\text{ext}}.
$$

지금은 contact 힘 $\lambda$ 와 외력 $f_{\text{ext}}$ 까지 포함한 general form이고,  
ABA는 이걸 $O(n)$ 으로 푸는 알고리즘.

### 2.1 ABA의 general 단계 (트리구조에 대해)

**1) Upward pass (leaf → root): articulated-body inertia와 bias force**

각 링크 $i$ 에 대해:

- 초기화:
	$$
	I_i^A = I_i \quad(\text{articulated inertia})
	$$
	 
	$$
	p_i^A = v_i \times^*(I_i v_i) - f_i^{\text{ext}}
	$$
- 자식 링크들이 있으면, 그들의 효과를 fold-in:
	$$
	U_j = I_j^A S_j
	$$
	 
	$$
	d_j = S_j^\top U_j
	$$
	 
	$$
	u_j = \tau_j - S_j^\top p_j^A
	$$
	 
	$$
	I_{\text{parent}}^A \leftarrow I_{\text{parent}}^A + X_{j\leftarrow p}^\* \left(I_j^A - \frac{1}{d_j} U_j U_j^\top\right) X_{j\leftarrow p}
	$$
	 
	$$
	p_{\text{parent}}^A \leftarrow p_{\text{parent}}^A + X_{j\leftarrow p}^\* \left(p_j^A + I_j^A c_j + \frac{1}{d_j} U_j u_j\right)
	$$
	여기서 $c_j = v_j \times (S_j \dot q_j)$ .

우리 모델은 child가 하나라서 구조가 간단해진다.

**2) Root에서 base acceleration 계산**

floating base는 일반적인 external wrench까지 포함해서:

$$
a_0 = {I_0^A}^{-1}\left( f_0^{\text{ext}} - p_0^A \right)
$$

(고정 base면 $a_0$ 는 0 또는 중력 보상에 따라 정해진 값.)

**3) Downward pass (root → leaf): joint accel, link accel**

각 자식 링크 $j$ 에 대해:

$$
a_j = X_{j\leftarrow p} a_p + c_j
$$
 
$$
\ddot q_j = \frac{1}{d_j} \left( u_j - U_j^\top a_j \right)
$$
 
$$
a_j \leftarrow a_j + S_j \ddot q_j
$$

이렇게 내려가면서 모든 $\ddot q_j$ 와 $a_j$ 를 얻는다.

---

### 2.2 우리 2-link 모델에 적용

이제 모델:

- 링크 0: base
- 링크 1: leg (1 DoF)

#### Step 0: Kinematics (RNEA와 동일한 forward kinematics)

1. base velocity/accel:
	$$
	v_0, a_0
	$$
	(보통 ABA에서는 “unknown base acceleration”을 root 단계에서 풀어냄)
2. 자식 링크 1:
	$$
	v_1 = X_{1\leftarrow 0} v_0 + S_1 \dot q_h,
	\quad
	c_1 = v_1 \times (S_1 \dot q_h)
	$$

---

#### Step 1: Upward pass (leaf → root)

1. 링크 1:
- 초기 articulated inertia:
	$$
	I_1^A = I_1
	$$
- bias force:
	$$
	p_1^A = v_1 \times^*(I_1 v_1) - f_1^{\text{ext}}
	$$
- articulated quantities:
	$$
	U_1 = I_1^A S_1 = I_1 S_1
	$$
	 
	$$
	d_1 = S_1^\top U_1 = S_1^\top I_1 S_1
	$$
- joint 쪽 generalized input:
	$$
	u_1 = \tau_h - S_1^\top p_1^A
	$$
1. 링크 0 (base):
- 초기:
	$$
	I_0^A = I_0,\quad p_0^A = v_0 \times^*(I_0 v_0) - f_0^{\text{ext}}
	$$
- 자식 링크 1 fold-in:
	$$
	I_0^A \leftarrow I_0^A + X_{1\leftarrow 0}^\* \big( I_1^A - \frac{1}{d_1} U_1 U_1^\top \big) X_{1\leftarrow 0}
	$$
	 
	$$
	p_0^A \leftarrow p_0^A + X_{1\leftarrow 0}^\* \left( p_1^A + I_1^A c_1 + \frac{1}{d_1} U_1 u_1 \right)
	$$

이제 루트에 대해서 “전체 articulated inertia와 bias force”가 모였다.

---

#### Step 2: Root (base) acceleration

floating base이므로, base generalized acceleration은:

$$
a_0 = {I_0^A}^{-1} \big( f_0^{\text{ext}} - p_0^A \big)
$$

(외력이 없다면 $f_0^{\text{ext}} = 0$ . 중력은 보통 $p_0^A$ 안에 들어감.)

---

#### Step 3: Downward pass (joint accel)

1. 링크 1:
- 부모 accel 전파:
	$$
	a_1^{(0)} = X_{1\leftarrow 0} a_0 + c_1
	$$
- joint acceleration:
	$$
	\ddot q_h = \frac{1}{d_1} \left( u_1 - U_1^\top a_1^{(0)} \right)
	$$
- 실제 링크 accel:
	$$
	a_1 = a_1^{(0)} + S_1 \ddot q_h
	$$

이렇게 해서 최종적으로:

- base spatial accel $a_0$ (→ generalized $\ddot q_b$ 로 변환 가능),
- joint accel $\ddot q_h$

를 모두 얻는다. 이걸 generalized acceleration $\ddot q$ 로 묶으면:

$$
\ddot q =
\begin{bmatrix}
\ddot q_b \\[3pt]
\ddot q_h
\end{bmatrix}
= f_{\text{FD}}(q,\dot q,\tau, f_{\text{ext}}).
$$

contact force $\lambda$ 까지 포함해서 constraint를 만족시키고 싶다면, 위에 rigid contact KKT:

$$
\begin{bmatrix}
M & -J^\top \\
J & 0
\end{bmatrix}
\begin{bmatrix}
\ddot q \\ \lambda
\end{bmatrix}
=
\begin{bmatrix}
S^\top\tau - h \\ -\dot J \dot q
\end{bmatrix}
$$

를 “constrained ABA” 형태로 푸는 쪽으로 일반화하면 되고, 이건 Katayama/Ohtsuka 논문이나 Pinocchio, crocoddyl이 실제로 하고 있는 방향이야.

---

## 3\. 요약: 이 미니 leg 모델에서 이해해야 할 포인트

1. **RNEA**
	- Forward:
		- base에서 시작해 $v_0, a_0$ → hip joint → $v_1, a_1$
	- Backward:
		- 링크 1에서 $f_1 = I_1 a_1 + v_1\times^*(I_1 v_1)$ , $\tau_h = S_1^\top f_1$
		- base에서 $f_0 = I_0 a_0 + v_0 \times^*(I_0 v_0) + X^\* f_1$
	- generalized force:
		$$
		\mathbf b =
		\begin{bmatrix}
		f_0\\
		\tau_h
		\end{bmatrix}
		= M(q)\ddot q + h(q,\dot q).
		$$
	- 이게 논문에서 말하는 “RNEA로 $b$ 계산”이고,  
		base 방정식 → $\lambda$ , joint 방정식 → $\tau$ 로 split.
2. **ABA**
	- Upward:
		- 링크 1에서 $I_1^A, p_1^A, U_1, d_1, u_1$
		- base에서 fold-in 해서 $I_0^A, p_0^A$
	- Root:
		- $a_0 = {I_0^A}^{-1}(f_0^{\text{ext}} - p_0^A)$
	- Downward:
		- $a_1^{(0)} = X a_0 + c_1$
		- $\ddot q_h = \frac{1}{d_1}(u_1 - U_1^\top a_1^{(0)})$
		- $a_1 = a_1^{(0)} + S_1 \ddot q_h$
	→ 이렇게 해서 forward dynamics $\ddot q$ 를 얻는다.

---

원하면 다음 단계로:

- 이 2-link 예제를 **아예 좌표를 정해서** (예: base는 world와 정렬, hip joint는 단순한 pitch)  
	$I_0, I_1, X_{1\leftarrow 0}$ 를 구체적인 행렬로 놓고,
	- RNEA를 symbolic로 돌려서 $b = M\ddot q + h$ 를 직접 분리하고,
	- ABA로 $\ddot q$ 를 구하는 과정을  
		**진짜로 손으로 풀어 보는 노트** 를 만들어볼 수도 있어.

그 버전까지 보고 싶으면, “이제 진짜 좌표/질량/길이까지 넣어서 한 번 풀어보자”고 말해줘. 그땐 2D planar(roll/pitch만)로 더 단순화해서 끝까지 전개해보자.

---

그 전에 RENA 에서 forward backward pass에서 한줄한줄 식이 그렇게 전개되는 물리적 이유, 또 마찬가지로 ABA에서 그렇게 전개되는 물리적 이유 까지 디테일하게 포함한 설명을 부탁해. 그리고 왜 RENA에서 external force를 0으로 가정하는거야? contact force \\lambda는 이런 가정하에 구한 b로 구한다는게 좀 이상한거 아니야?

---

좋은 포인트들을 정확히 찔렀어.  
이제 진짜 “왜 저 식들이 그렇게 생겼는지”까지 포함해서 차근차근 정리해볼게.

---

## 1\. RNEA: forward / backward pass가 왜 그런 식인지

### 1.1 한 개 강체에 대한 Newton–Euler부터

단일 강체 $i$ 에 대해 (spatial notation으로):

- $v_i \in \mathbb R^6$ : 공간속도 (각속도 + 선속도)
- $a_i \in \mathbb R^6$ : 공간가속도
- $I_i \in \mathbb R^{6\times 6}$ : 공간관성
- $f_i \in \mathbb R^6$ : 강체에 “조인트 쪽으로” 전달되는 접속 렌치 (joint reaction wrench)
- $f_i^{\text{ext}}$ : 바깥에서 이 링크에 작용하는 외력 (중력, 접촉, push 등 다 포함)

**Newton–Euler 방정식(공간벡터 버전)**

$$
f_i + f_i^{\text{ext}} = I_i a_i + v_i \times^\* ( I_i v_i )
$$
- $I_i a_i$ : 관성 × 가속도 → 질량중심 기준의 $ma$ + 회전에 대한 $I\alpha$
- $v_i \times^\* (I_i v_i)$ : 원심, 코리올리 등 속도 때문에 생기는 “관성력”
- 왼쪽 $f_i + f_i^{\text{ext}}$ : 링크에 작용하는 모든 외력 = 관성력

그래서 보통 정리해서

$$
f_i = I_i a_i + v_i \times^\* (I_i v_i) - f_i^{\text{ext}}
$$

이 **딱 RNEA backward pass의 핵심 한 줄** 이야:

“link i가 부모 쪽으로 전달해야 하는 조인트 렌치 = 관성력 + 속도비아스력 − 외력”

---

### 1.2 Forward pass: 속도/가속도 전파 식의 물리적 의미

부모 링크 $p$ → 자식 링크 $i$ 로 가는 1-DoF joint가 있다고 하자.

- 부모 공간속도/가속도: $v_p, a_p$
- joint 위치에 해당하는 공간변환: $X_{i\leftarrow p}$
- joint DOF의 motion subspace: $S_i \in \mathbb R^{6 \times 1}$
- joint 속도, 가속도: $\dot q_i, \ddot q_i$

**(1) 속도 전파**

$$
v_i = X_{i\leftarrow p} v_p + S_i \dot q_i
$$

물리적 해석:

- $X_{i\leftarrow p} v_p$ : 부모가 움직이면, 그 움직임이 자식 프레임 기준으로 어떻게 보이는지 (회전+병진)
- $S_i \dot q_i$ : 해당 joint를 스스로 돌렸을 때 생기는 상대속도  
	(예: pitch joint면 y축 회전 속도 $\dot q_i$ 가 각속도 부분에 들어감)

그래서 “부모 운동 + joint 상대운동 = 자식 링크 운동”

---

**(2) 가속도 전파**

$$
a_i = X_{i\leftarrow p} a_p + S_i \ddot q_i + v_i \times (S_i \dot q_i)
$$
- $X_{i\leftarrow p} a_p$ : 부모의 가속도가 자식 기준으로 옮겨진 것
- $S_i \ddot q_i$ : joint 자체의 각가속도
- $v_i \times (S_i \dot q_i)$ : 속도 때문에 생기는 **추가 항** (코리올리/원심)

이 마지막 term이 중요한데, 본질적으로

$$
a = \dot v = \frac{d}{dt}(X v_p + S \dot q)
$$

를 전개하면

- $X \dot v_p \to X a_p$
- $S \ddot q$ 그대로
- - $\dot X v_p + v \times S\dot q$ 같은 형태의 속도-속도 항이 튀어나옴  
		→ spatial vector formalism에서 이게 간단히 $v \times (S \dot q)$ 로 정리된 것

즉, “joint가 회전하면서 이미 돌고 있는 링크에 추가적인 ‘구심/코리올리 가속도’를 만든다”는 물리적 효과.

이게 RNEA forward pass의 두 줄:

---

### 1.3 Backward pass: 힘/토크 전파 식의 물리적 의미

**(1) 각 링크에서 조인트로 전달되는 렌치**

$$
f_i = I_i a_i + v_i \times^\* (I_i v_i) - f_i^{\text{ext}}
$$
- 앞에서 본 Newton–Euler 결과 그대로:
	- 링크 $i$ 를 가속시키기 위해 필요한 관성력 + 속도비아스력에서  
		“외력이 이미 담당하고 있는 부분”을 빼고 나머지를 joint가 책임져야 함.

**(2) joint generalized force (토크)**

$$
\tau_i = S_i^\top f_i
$$
- $S_i$ : joint축 방향의 6D “속도 방향”
- $f_i$ : 링크가 부모 방향으로 밀어주는 6D 힘/모멘트
- $S_i^\top f_i$ : 그 중에서 joint 자유도에 해당하는 방향(한 축)을 따라 얼마만큼의 파워가 전달되는지 = generalized force

즉, “joint에서 실제로 집어넣어야 하는 토크/힘 = 링크가 그 축 방향으로 요구하는 힘의 크기”

**(3) 부모로의 힘 전파**

$$
f_p \leftarrow f_p + X_{i\leftarrow p}^\* f_i
$$
- $X_{i\leftarrow p}^\*$ 는 렌치를 자식 → 부모 프레임으로 가져오는 변환
- 물리적으로: “자식 링크가 joint를 통해 부모에게 전달하는 힘”을 부모 free-body에서 외력처럼 더하는 것

그래서 backward pass는 결국:

1. 각 링크에 대해 Newton–Euler로 렌치 계산
2. 그 렌치를 joint를 통해 부모에게 올려 보내면서
3. joint축 방향 분을 토크로 뽑아서 $\tau_i$ 로 가져오는 과정

---

## 2\. ABA: 왜 그런 식으로 “articulated body inertia”가 업데이트되는지

ABA는 사실 “전체 강체계의 $M \ddot q + h = S^\top \tau$ ”를  
**순차적으로 Schur complement를 써서 없애는(제거하는)** 과정의 빠른 구현이라고 보면 돼.

### 2.1 직관: 한 단계의 2-link를 예로

부모 p – 자식 i, 하나의 1-DOF joint를 생각하자.

이 둘만 볼 때의 지역 시스템은 (공간벡터 표현으로):

$$
\begin{bmatrix}
I_p & 0 & -X^\* & 0\\
0 & I_i & 0 & -S\\
X & 0 & 0 & 0\\
0 & S^\top & 0 & 0
\end{bmatrix}
\begin{bmatrix}
a_p\\
a_i\\
f\\
\tau_i
\end{bmatrix}
=
\text{bias + 외력}
$$

이걸 조금 더 깔끔히 쓰면,

- 링크 i만 떼고 보면:
	$$
	I_i a_i + \dots = S_i \tau_i + X^\* f_p
	$$
- joint constraint로 인해 $a_i = X a_p + S \ddot q_i + c_i$

이걸 풀어서 $a_i$ 와 $\ddot q_i$ 를 **부모 관점에서의 등가 inertia + bias** 로 압축하면:

- 부모 입장에서는 자식 subtree가
	$$
	I_p' = I_p + X^\* \left(I_i^A - \frac{1}{d_i} U_i U_i^\top\right) X
	$$
	 
	$$
	p_p' = p_p + X^\* \left( p_i^A + I_i^A c_i + \frac{1}{d_i} U_i u_i \right)
	$$
	처럼 보인다.
- 여기서
	- $I_i^A$ : 자식 subtree의 “articulated inertia”
	- $p_i^A$ : 자식 subtree의 “bias force”
	- $U_i = I_i^A S_i$
	- $d_i = S_i^\top U_i$
	- $u_i = \tau_i - S_i^\top p_i^A$

이 식들은 실제로 “(a\_p, \\ddot q\_i)를 unknown으로 하는 미니 KKT 시스템을 풀고 $\ddot q_i$ 를 제거한 결과(= Schur complement)”야.

즉:

- “자식 링크 + 그 아래 모든 것”을 joint를 통해 부모에 붙어 있는 **등가 강체** 로 보는 개념  
	→ 이것 때문에 이름이 “articulated body inertia”

---

### 2.2 ABA의 세 단계와 물리적 의미

**(1) Upward pass: 자식 → 부모로 압축**

각 링크 $i$ 에서:

- $I_i^A$ 초기값: 그 링크 자신의 관성
- $p_i^A = v_i \times^\*(I_i v_i) - f_i^{\text{ext}}$ :  
	“나는 지금 속도 때문에 이런 관성력/원심력이 생기고, 외력도 맞고 있다.  
	아직 가속도는 모르지만, 그 모든 걸 부모에게 넘겨줄 ‘bias force’로 잡아두자.”

자식 링크들의 정보를 부모로 올리며:

- $U_i = I_i^A S_i$ : joint축 방향 inertia
- $d_i = S_i^\top U_i$ : 그 joint에서 느끼는 scalar inertia (일종의 “관성 스칼라”)
- $u_i = \tau_i - S_i^\top p_i^A$ :  
	joint에 걸린 토크에서 bias force가 joint축으로 작용하는 부분을 빼 준 것 → 순수하게 가속도에 쓰일 “net 힘”

그리고 이걸 조합해서 부모에서 보는 등가 inertia, bias를 업데이트:

- $I_p^A \leftarrow I_p^A + X^\*( I_i^A - \frac{1}{d_i} U_i U_i^\top ) X$  
	→ “subtree 전체를 joint로 묶어서 본, 등가 관성”
- $p_p^A \leftarrow p_p^A + X^\*( p_i^A + I_i^A c_i + \frac{1}{d_i} U_i u_i )$  
	→ “subtree에서 올라오는 bias force + 가속도와 관련된 term 추려서 부모쪽 bias에 합침”

이게 바로 “subtree를 한 방에 줄여서(압축해서) 부모에 붙이는 과정”.

---

**(2) Root에서 base 가속도 계산**

모든 자식을 fold-in해서 얻은 루트의 articulated inertia, bias에 대해

$$
I_{\text{root}}^A a_{\text{root}} = f_{\text{ext,root}} - p_{\text{root}}^A
$$

→

$$
a_{\text{root}} = {I_{\text{root}}^A}^{-1} \big( f_{\text{ext, root}} - p_{\text{root}}^A \big)
$$
- 전체 시스템을 하나의 큰 강체로 보는 것과 동등.
- base를 자유롭게 떠 있는 rigid body라고 보면,
	- 외력이 $f_{\text{ext,root}}$ ,
	- bias가 $p_{\text{root}}^A$ ,
	- 관성이 $I_{\text{root}}^A$  
		→ 가속도는 그냥 $I^{-1}(f-p)$ .

---

**(3) Downward pass: 부모 → 자식으로 joint 가속도 풀기**

이제 루트 가속도를 알았다:

각 자식 링크 $i$ 에 대해:

- 부모 가속도 전달:
	$$
	a_i^{(0)} = X_{i\leftarrow p} a_p + c_i
	$$
	(joint 상대운동으로 인한 kinematic acceleration 포함)
- joint 가속도:
	$$
	\ddot q_i = \frac{1}{d_i} \big( u_i - U_i^\top a_i^{(0)} \big)
	$$
	→ “local KKT에서 qdd를 explicit로 푼 결과” 그대로
- 링크 최종 가속도:
	$$
	a_i = a_i^{(0)} + S_i \ddot q_i
	$$

즉, upward에서 “관성/편향을 위로 모으며 Schur complement”를 하고,  
downward에서 “그 때 제거했던 joint 가속도를 다시 복원”하는 구조.

---

## 3\. 그럼 external force는 왜 RNEA에서 0으로 두는가?

여기서 핵심은 **RNEA를 어디에 쓰고 있는지에 따라 다르다** 는 거야.

일반식:

$$
M(q)\ddot q + h(q,\dot q) = S^\top \tau + J^\top \lambda + f_{\text{ext}}
$$

여기서:

- $M \ddot q + h$ : **좌변** → 내부 관성 + bias (코리올리, 중력 등)
- $S^\top\tau$ : actuator가 넣어주는 generalized force
- $J^\top \lambda$ : 접촉 렌치가 만들어내는 generalized force
- $f_{\text{ext}}$ : body에 작용하는 기타 외력(바람, 줄,…)

### 3.1 용도 1: “inverse dynamics” (지금 HyQ/논문 snippet에서 하는 것)

이 경우는:

- $(q, \dot q, \ddot q)$ 와
- 외력(또는 접촉력)이 **주어져 있다** 고 가정하고
- 필요한 actuator torque $\tau$ 를 구하는 문제.

Newton–Euler에서:

$$
\mathbf b = M\ddot q + h = \text{RNEA}(q,\dot q,\ddot q,f^{\text{ext}})
$$

그 다음

$$
S^\top \tau = \mathbf b - J^\top \lambda - f_{\text{ext}}
$$

→ 여기선 $\lambda, f_{\text{ext}}$ 가 주어져있거나 추정되어 있어야 한다.  
RNEA에 $f_i^{\text{ext}}$ 를 넣어주는 이유가 바로 이 케이스.

---

### 3.2 용도 2: “M, h를 계산하기 위한 black-box” (MPC, WBC에서 자주 쓰는 방식)

여기서는:

- 접촉력 $\lambda$ 를 **알고 있지 않다** (오히려 **결정변수**)
- 기타 외력도 별도 term으로 두고 싶다
- 그래서 $M$ 과 $h$ 만 분리해서 쓰고 싶다

이 때는 RNEA를 이렇게 쓴다:

1. **외력/접촉력을 0으로 놓고** ( $f^{\text{ext}}=0, \lambda=0$ )
2. 여러 번 RNEA를 호출해서
	- $\ddot q = e_i$ 일 때의 출력 → $M$ 의 i번째 column
	- $\ddot q = 0$ 일 때의 출력 → $h$

즉, 이 모드에서는 \*\*RNEA가 “외력을 제외한 관성+bias를 만들어내는 엔진”\*\*으로 쓰이고,  
contact/외력은 나중에 오른쪽 항에서 $J^\top \lambda + f_{\text{ext}}$ 로 취급한다.

이 모드는 Katayama/Ohtsuka 논문처럼:

$$
M(q) a + h(q,v) - J^\top\lambda = S^\top u
$$

같은 형태에서 $M,h$ 를 얻으려고 할 때 사용.

---

### 3.3 네가 본 HyQ inverse dynamics snippet의 경우

HyQ 논문에서 했던 것:

$$
\underbrace{\mathbf{M}
\begin{bmatrix}
\ddot q_b\\ \ddot q_q
\end{bmatrix}
+
\begin{bmatrix}
h_b\\ h_q
\end{bmatrix}}_{b =
\begin{bmatrix}
b_b\\ b_q
\end{bmatrix}
}
=
\begin{bmatrix}
0\\ \tau
\end{bmatrix}
+
\begin{bmatrix}
J_{cb}^\top\\ J_{cq}^\top
\end{bmatrix}\lambda
$$

그리고

- base식:
	$$
	b_b = J_{cb}^\top \lambda
	\Rightarrow \lambda = J_{cb}^{+\top} b_b
	$$
- joint식:
	$$
	b_q = \tau + J_{cq}^\top \lambda \Rightarrow \tau = b_q - J_{cq}^\top \lambda
	$$

여기서 $b = M\ddot q + h$ 를 계산할 때 RNEA는 **외부 힘을 0으로 두고** 계산하고 있어.

이게 이상해 보일 수 있는데, 실제로는 이렇게 보는 게 맞다:

1. RNEA로 계산된 $b_b$ 는 “원하는 base 가속도 $\ddot q_b$ 를 만들기 위해 **바닥이 base에 가해야 하는 총 6D 렌치** ”야.  
	(joint torque의 도움을 고려한 후의 net 요구 렌치)
2. 접촉력 $\lambda$ 는 그 렌치를 발을 통해 분배해서 만드는 것:
	$$
	J_{cb}^\top \lambda \approx b_b
	$$
3. 따라서 이 사용에서는 “외력 = 접촉력”이고, RNEA에서는 아직 그걸 **explicit하게 넣지 않은 상태** 로 계산해 두었다가, base 식에서 그걸 $\lambda$ 로 생각하면서 풀어서 구하는 구조야.

즉,

- RNEA: “외력 안 넣고” → “base에 필요한 net wrench” 계산
- base eq + contact Jacobian: 그 net wrench를 만들어줄 수 있는 $\lambda$ 를 구함
- joint eq: 그 $\lambda$ 까지 고려해서 필요한 $\tau$ 를 구함

이걸 “외력을 0으로 둔 게 이상하다”고 느끼는 건,

> 원래 Newton–Euler는 f\_ext가 있어야 balance가 맞는데, 이걸 0으로 두면 틀린 거 아냐?

라는 직감 때문인데,

- 여기서 RNEA는 “물리 시뮬레이션”이 아니라 “필요한 general force를 계산하는 도구”로 쓰이고 있고,
- 그때 외력은 “나중에 $\lambda$ 로 표현할 것”이므로,  
	우선 **순수 관성+중력+코리올리만 모아서** LHS를 만든다고 보는 게 더 맞다.

---

## 4\. 요약

1. **RNEA forward pass**
	- 부모 운동 + joint 상대운동 → 자식 속도
	- 부모 가속도 + joint 각가속도 + 속도×속도 비아스 → 자식 가속도
2. **RNEA backward pass**
	- 각 링크에 대해 Newton–Euler로 “관성+속도비아스–외력”을 계산
	- joint axis로 투영해서 generalized torque를 얻고
	- 그 나머지 렌치를 부모에게 올려보냄
3. **ABA**
	- upward: subtree를 한 덩어리 “articulated body inertia + bias force”로 압축  
		→ Schur complement로 joint 가속도를 제거한 효과
	- root에서 base 가속도 계산:  
		$\,a_0 = {I_0^A}^{-1}(f_{\text{ext}} - p_0^A)$
	- downward: 부모 가속도로부터 joint 가속도 복원:  
		$\ddot q_i = (u_i - U_i^\top a_i^{(0)})/d_i$
4. **외력/접촉력을 0으로 두는 이유**
	- “inverse dynamics” 용도에서는 RNEA에 실제 외력/접촉을 넣어서 $\tau$ 를 계산.
	- “M, h term만 뽑기” 용도에서는 RNEA를  
		**$f^{\text{ext}}=\lambda=0$** 상태에서 호출해서  
		순수 $M\ddot q + h$ 를 만들고,  
		접촉력/외력은 나중에 $J^\top \lambda + f_{\text{ext}}$ 로 별도 취급.
	- HyQ/whole-body inverse dynamics에서 base식으로 $\lambda$ 를 구하는 경우는  
		바로 이 후자 케이스:  
		RNEA는 “필요한 net wrench”를 주고,  
		그 wrench를 foot contact force로 분배해서 $\lambda$ 를 찾아냄.

---

만약 다음 단계로,

- 이걸 실제 “2-link(6 DoF base + 1 joint)” 모델에
- 아주 구체적인 좌표계/질량/길이를 박아서
- RNEA 한 줄씩 전개해서 $b = M\ddot q + h$ 를 직접 분리해보고,
- 같은 모델에 ABA도 적용해서 $\ddot q$ 를 유도하는

**완전 수식 노트 버전** 을 만들고 싶으면,  
“2D planar simplified 예제로 끝까지 풀어보자”라고 해줘.  
그럼 정말 한 줄씩 전개하는 계산용 노트를 만들어줄게.

---

아주 잠깐만 뭐 물어볼게 Must deal with contact dynamics which itself a optimization problem. We can use several way to relax them to bring them in differentiable bilevel optimization framework. 이게 맞는말같아?

---

개념도, 방향도 다 괜찮은 말인데  
영어랑 뉘앙스를 조금만 다듬으면 더 정확해져 👍

### 개념적으로

- 접촉 다이나믹스(특히 rigid contact + 마찰)는
	- LCP, QP, MPCC 같은 **하위 최적화 문제** / **보완성 문제** 로 자주 표현되고
	- 그래서 “simulation step 자체가 optimization”이라고 보는 게 맞아.
- 이걸 상위 레벨 OCP / 학습 문제와 합치면 **bilevel 구조** 가 되고,
- complementarity를 완화(softening, smoothing, penalty, barrier 등)하면  
	→ **미분 가능한 bilevel/implicit layer** 로 만들 수 있다, 라는 이야기≒ 네가 말한 내용.

그래서 논리적으로는 OK.

---

### 문장 다듬기 (조금 더 자연스럽게)

조금 더 자연스럽고 정확하게 쓰면 예를 들어:

> We must handle contact dynamics, which can themselves be formulated as an optimization (or complementarity) problem.  
> By appropriately relaxing the contact constraints, we can embed them into a differentiable bilevel optimization framework.

조금 더 디테일 넣고 싶으면:

> In legged robotics, contact dynamics (e.g., normal forces and friction) are often formulated as a lower-level optimization or complementarity problem. By relaxing or smoothing these constraints, we can bring the contact model into a differentiable bilevel optimization framework and apply gradient-based methods.

정리하면:

- “which itself a optimization problem” → **which can itself be formulated as an optimization problem**
- “several way to relax them to bring them in” → **several ways to relax them and embed them into**

이 정도만 고치면 논문 문장으로 써도 무리 없을 듯!