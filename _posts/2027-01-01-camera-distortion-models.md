---
layout: post
title: "카메라 왜곡 모델 3가지: KB 어안, NVIDIA F-theta, 앞유리(windshield)"
date: 2027-01-01
tags: [Camera Calibration, Fisheye, Kannala-Brandt, F-theta, Windshield, NVIDIA NCore]
---

KB와 F-theta는 **렌즈**가 빛을 어떻게 꺾는지, 앞유리 모델은 **렌즈 앞의 유리**가 빛을 어떻게 꺾는지를 나타낸다. 그래서 KB와 F-theta는 둘 중 하나를 고르고 앞유리 모델은 그 앞에 덧붙인다. 세 모델의 수식과 의미, 차이를 정리했다.

NVIDIA 모델의 수식은 공개 문서인 NCore Sensor Models를 따랐고, 예제 숫자는 설명하려고 만든 값이다.

---

## 1. 30초 요약

> 카메라 모델은 3차원 광선이 몇 번째 픽셀에 맺히는지 정하는 함수입니다. 핀홀 모델은 화각이 180도에 가까워지면 쓸 수 없어서 어안 카메라는 광축에서 벌어진 각도 θ로 픽셀 거리를 계산합니다. KB는 θ의 홀수차 다항식에 초점거리를 곱하고 NVIDIA F-theta는 θ의 5차 다항식이 픽셀 거리를 바로 냅니다. 둘 다 중심에서 사방으로 똑같이 휘는 렌즈 모델입니다. 앞유리는 위아래가 다르게 휘기 때문에 광선이 렌즈에 닿기 전에 가로 각과 세로 각을 따로 고쳐 주는 모델을 하나 더 붙입니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

| | KB 어안 | NVIDIA F-theta | NVIDIA 앞유리 |
|---|---|---|---|
| 무엇의 왜곡인가 | 렌즈 | 렌즈 | 렌즈 앞의 유리 |
| 입력과 출력 | 각도 → 픽셀 | 각도 → 픽셀 | 광선 → 휘어진 광선 |
| 다항식 | θ의 1, 3, 5, 7, 9차 | θ의 0~5차 전부 | 가로 각, 세로 각의 2변수 다항식 |
| 왜곡 모양 | 중심 대칭 | 중심 대칭 | 비대칭 가능 |
| 혼자 쓸 수 있나 | 예 | 예 | 아니오, 렌즈 모델과 함께 |
{: .table}

---

## 2. 왜 핀홀로는 안 되는가

광축은 카메라가 정면으로 바라보는 축이다. 카메라 좌표는 $x$가 오른쪽, $y$가 아래, $z$가 앞이다. 광선 $$(x, y, z)$$가 광축에서 벌어진 각도를 $$\theta$$, 주점(광축이 영상과 만나는 점)에서 픽셀까지의 거리를 $$r$$이라고 하자. 세 모델 모두 이 $$\theta$$에서 출발하거나 $$\theta$$를 바꾼다.

$$\theta = \operatorname{arctan2}\left(\sqrt{x^2 + y^2},\; z\right)$$

핀홀 모델은 다음과 같다.

$$r = f \tan\theta$$

$$\tan\theta$$는 90도에서 무한대가 된다. 화각 190도 카메라는 한쪽으로 95도까지 보는데 핀홀에는 이 광선이 맺힐 자리가 없다. 어안 렌즈는 각도에 거의 비례하게 맺히도록 만든다.

$$r \approx f\,\theta$$

이러면 95도도 유한한 픽셀이 된다. 실제 렌즈는 이 직선에서 조금씩 벗어나고 그 차이를 다항식으로 맞춘 것이 KB와 F-theta다.

![핀홀, KB, F-theta의 각도와 픽셀 거리]({{ '/assets/images/posts/camera-distortion-models/projection_curves.png' | relative_url }})

$$f = 500$$일 때 60도 광선은 핀홀에서 866픽셀, KB 예제에서 513픽셀 떨어진 곳에 맺힌다.

---

## 3. KB 모델 (Kannala-Brandt)

OpenCV의 fisheye 모델이 이것이다.

**1단계. 각도에 왜곡을 준다.**

$$\delta(\theta) = \theta\left(1 + k_1\theta^2 + k_2\theta^4 + k_3\theta^6 + k_4\theta^8\right)$$

**2단계. 초점거리를 곱해 픽셀로 바꾼다.**

$$\begin{bmatrix} u \\ v \end{bmatrix} = \begin{bmatrix} f_u\,\delta(\theta)\,\dfrac{x}{\sqrt{x^2+y^2}} + u_0 \\ f_v\,\delta(\theta)\,\dfrac{y}{\sqrt{x^2+y^2}} + v_0 \end{bmatrix}$$

| 기호 | 의미 |
|---|---|
| $$f_u, f_v$$ | 초점거리(픽셀). 중심 근처에서 각도 1라디안이 몇 픽셀인지 |
| $$u_0, v_0$$ | 주점 |
| $$k_1 \sim k_4$$ | 이상적인 어안 $$r = f\theta$$에서 벗어난 정도. 모두 0이면 이상적인 어안 |
{: .table}

$$x/\sqrt{x^2+y^2}$$와 $$y/\sqrt{x^2+y^2}$$는 **방향**이고 $$\delta(\theta)$$는 **거리**다. 방향은 그대로 두고 거리만 바꾸므로 왜곡이 중심 대칭이다.

**왜 홀수차만 쓰는가.** 괄호를 풀면 $$\theta, \theta^3, \theta^5, \theta^7, \theta^9$$만 남는다. 중심 대칭 렌즈에서는 각도가 반대로 가면 맺히는 위치도 정확히 반대로 가야 한다. $$\delta(-\theta) = -\delta(\theta)$$를 만족하는 다항식이 홀수차 다항식이다.

**역방향(픽셀 → 광선).** 9차식이라 간단한 역함수가 없다. 뉴턴법으로 $$\theta$$를 반복해서 찾는다.

---

## 4. NVIDIA F-theta 모델

이름은 $$r = f\theta$$에서 왔다. NVIDIA의 F-theta는 이 직선을 5차 다항식으로 넓힌 것이다.

**1단계. 각도를 바로 픽셀 거리로 바꾼다.**

$$\delta = c_0 + c_1\theta + c_2\theta^2 + c_3\theta^3 + c_4\theta^4 + c_5\theta^5$$

**2단계. 방향을 곱하고 주점을 더한다.**

$$\begin{bmatrix} u \\ v \end{bmatrix} = \begin{bmatrix} c & d \\ e & 1 \end{bmatrix} \cdot \frac{\delta}{\sqrt{x^2+y^2}} \begin{bmatrix} x \\ y \end{bmatrix} + \begin{bmatrix} u_0 \\ v_0 \end{bmatrix}$$

| 기호 | 의미 |
|---|---|
| $$c_0$$ | 중심에서의 픽셀 거리. 보통 0 |
| $$c_1$$ | **KB의 초점거리 $$f$$에 해당**(픽셀/라디안) |
| $$c_2 \sim c_5$$ | 직선에서 벗어난 정도 |
| $$c, d, e$$ | 가로세로 비율과 기울어짐. 기본값은 $$c=1, d=0, e=0$$ |
| max_angle | 이 모델을 믿을 수 있는 최대 각도 |
{: .table}

필요하면 렌즈가 살짝 기울어진 효과를 나타내는 접선 왜곡 $$t_0, t_1$$도 넣을 수 있다. 0이 아니면 max_angle이 90도보다 작아야 한다.

**초점거리가 따로 없다.** KB는 $$f$$와 왜곡 계수가 나뉘어 있고 F-theta는 $$c_1$$ 안에 초점거리가 들어 있다.

**변환 공식을 두 개 저장한다.** 카메라 모델은 양쪽으로 쓴다.

| 방향 | 언제 쓰나 | F-theta에 저장된 식 |
|---|---|---|
| 각도 → 픽셀 거리 | LiDAR 점을 사진 위에 찍을 때 | 5차 다항식 하나 |
| 픽셀 거리 → 각도 | 사진의 픽셀이 어느 방향인지 알고 싶을 때 | 5차 다항식 하나 더 |
{: .table}

5차식은 거꾸로 푸는 간단한 공식이 없다. 그래서 반대 방향도 5차식으로 비슷하게 맞춰 따로 저장한다. 하나는 캘리브레이션으로 구한 **원본**이고 다른 하나는 원본을 거꾸로 흉내 낸 **근사**다. 어느 쪽이 원본인지는 reference_poly에 적혀 있다.

근사라서 갔다가 돌아오면 값이 조금 달라진다. 예제 렌즈에서 60도는 513.392픽셀이 되고 이를 다시 각도로 바꾸면 59.9997도가 된다. 0~95도에서 왕복 오차는 최대 0.03픽셀이었다. 근사를 대충 맞추면 이 오차가 커진다. 정밀한 계산에는 원본 식을 쓰고 반대 방향이 필요하면 원본을 뉴턴법으로 푼다.

---

## 5. KB와 F-theta는 무엇이 다른가

그림에서 보듯 두 곡선은 거의 겹친다. 같은 렌즈를 **다른 식으로 적은 것**에 가깝다.

| | KB | F-theta |
|---|---|---|
| 다항식의 결과 | 왜곡된 각도, 여기에 $$f$$를 곱함 | 픽셀 거리 |
| 차수 | 홀수차만, 9차까지 | 모든 차수, 5차까지 |
| 초점거리 | $$f_u, f_v$$ | $$c_1$$과 $$c$$ |
| 역방향 | 뉴턴법 | 역방향 다항식 |
| 주로 쓰는 곳 | OpenCV, 많은 공개 도구 | NVIDIA 자율주행 도구 |
{: .table}

**변환할 때 계수를 그대로 옮기면 안 된다.** $$f_u = f_v = f$$일 때 같은 차수끼리 맞추면 이렇게 된다.

$$c_1 = f, \quad c_3 = f k_1, \quad c_5 = f k_2, \quad c_0 = c_2 = c_4 = 0$$

그런데 KB의 $$k_3$$(7차)과 $$k_4$$(9차)는 F-theta에 들어갈 자리가 없다. 예제 렌즈에서 0~95도를 비교했다.

| 방법 | 최대 오차 |
|---|---|
| 같은 차수끼리 그대로 옮김 | 12.5픽셀 |
| 곡선을 다시 맞춤(최소제곱) | 0.008픽셀 |
{: .table}

그래서 KB 곡선에서 점을 뽑아 F-theta 다항식을 다시 맞춘다. 이때 짝수차 계수도 0이 아니게 된다. 짝수차가 7차와 9차의 빈자리를 메우기 때문이다.

---

## 6. NVIDIA 앞유리 모델 (Bivariate Windshield)

차 안의 전방 카메라는 앞유리를 통해 밖을 본다. 앞유리는 비스듬하고 휘어 있어서 위쪽과 아래쪽에서 빛이 다르게 꺾인다. KB와 F-theta는 중심 대칭이라 이 차이를 나타내지 못한다.

![렌즈 왜곡과 앞유리 왜곡 비교]({{ '/assets/images/posts/camera-distortion-models/lens_vs_windshield.png' | relative_url }})

왼쪽 렌즈 왜곡은 모두 중심을 향한다. 오른쪽 앞유리 예제는 위쪽 점도 아래로, 아래쪽 점도 아래로 밀린다. 화살표는 잘 보이게 늘려 그렸다.

계산은 렌즈보다 **먼저** 한다.

~~~
바깥 광선 → [앞유리: 광선을 휘게 함] → 휘어진 광선 → [렌즈: KB 또는 F-theta] → 픽셀
~~~

**1단계. 광선을 가로 각과 세로 각으로 나눈다.** 광선은 길이가 1이라고 하자.

$$\phi = \arcsin(x), \qquad \theta = \arcsin(y)$$

여기서 $$\theta$$는 **세로 각**이다. 앞에 나온 광축에서 벌어진 각과 기호만 같고 뜻은 다르다.

**2단계. 두 각을 각각 2변수 다항식에 넣는다.**

$$\phi' = P_h(\phi, \theta), \qquad \theta' = P_v(\phi, \theta)$$

$$P(\phi, \theta) = c_0 + c_1\phi + c_2\phi^2 + (c_3 + c_4\phi)\,\theta + c_5\theta^2$$

**3단계. 휘어진 광선을 다시 만든다.**

$$(x', y', z') = \left(\sin\phi',\; \sin\theta',\; \sqrt{1 - \sin^2\phi' - \sin^2\theta'}\right)$$

이 광선을 KB나 F-theta에 넣으면 픽셀이 나온다.

세로 다항식 $$P_v$$를 예로 들면 계수의 뜻은 이렇다.

| 계수 | 의미 |
|---|---|
| $$c_0$$ | 전체가 위나 아래로 밀림 |
| $$c_3$$ | 세로 배율. **왜곡이 없으면 1** |
| $$c_5$$ | 위와 아래를 **같은 방향**으로 미는 비대칭 성분 |
| $$c_1, c_2, c_4$$ | 가로 위치에 따라 달라지는 몫 |
{: .table}

가로 다항식 $$P_h$$는 왜곡이 없으면 $$c_1 = 1$$이고 나머지가 0이다.

차수 $$N$$일 때 다항식 하나의 계수는 $$(N+1)(N+2)/2$$개다. 가로와 세로를 합치면 2차는 12개, 3차는 20개다. 이 모델은 카메라가 보는 영역 전체가 앞유리를 통과할 때만 쓴다.

---

## 7. 캘리브레이션에서 어려운 점

세 모델은 모두 미분이 되므로 보통 재투영 오차를 줄이는 최적화로 푼다. 재투영 오차는 모델이 예측한 픽셀과 실제로 찍힌 픽셀의 차이다.

$$\min_{\text{내부},\,\text{앞유리},\,\text{자세}} \; \sum_i \left\| \text{예측 픽셀}_i - \text{관측 픽셀}_i \right\|^2$$

문제는 **서로 다른 값이 비슷한 픽셀 변화를 만든다**는 점이다.

| 섞이는 값 | 이유 | 구분하려면 |
|---|---|---|
| 앞유리 $$c_0$$와 카메라 회전 | 둘 다 영상 전체를 민다 | 앞유리 상수항을 고정하거나, 자세를 다른 정보로 묶는다 |
| 앞유리 1차항과 초점거리 | 둘 다 영상을 늘리거나 줄인다 | 렌즈를 먼저 보정하고 앞유리를 나중에 푼다 |
| 주점과 작은 회전 | 중심 근처에서 거의 같은 이동 | 영상 가장자리까지 점을 고르게 둔다 |
| 고차 왜곡 계수끼리 | 좁은 각도에서는 곡선이 비슷하다 | 큰 각도의 점을 충분히 찍는다 |
{: .table}

그래서 표적을 영상의 위, 아래, 가장자리까지 고르게 두는 것이 중요하다. 오차 평균만 보지 말고 학습에 쓰지 않은 사진의 오차와 영상 위치별 오차를 같이 확인해야 한다.

---

## 8. 코드로 확인

~~~python
import numpy as np

def kb(ray, fu, fv, u0, v0, k):
    x, y, z = ray
    rho = np.hypot(x, y)
    t = np.arctan2(rho, z)                       # 광축에서 벌어진 각
    d = t * (1 + k[0]*t**2 + k[1]*t**4 + k[2]*t**6 + k[3]*t**8)
    s = d / rho if rho > 1e-12 else 1.0
    return np.array([fu * s * x + u0, fv * s * y + v0])

def ftheta(ray, c, u0, v0, cde=(1, 0, 0)):
    x, y, z = ray
    rho = np.hypot(x, y)
    t = np.arctan2(rho, z)
    d = sum(ci * t**i for i, ci in enumerate(c))  # 결과가 바로 픽셀 거리
    s = d / rho if rho > 1e-12 else 0.0
    A = np.array([[cde[0], cde[1]], [cde[2], 1.0]])
    return A @ (s * np.array([x, y])) + np.array([u0, v0])

def poly2(c, p, t):                               # 2차: c0 + c1 p + c2 p^2 + (c3 + c4 p) t + c5 t^2
    return c[0] + c[1]*p + c[2]*p**2 + (c[3] + c[4]*p)*t + c[5]*t**2

def windshield(ray, ch, cv):
    x, y, z = np.asarray(ray) / np.linalg.norm(ray)
    p, t = np.arcsin(x), np.arcsin(y)             # 가로 각, 세로 각
    a, b = np.sin(poly2(ch, p, t)), np.sin(poly2(cv, p, t))
    return np.array([a, b, np.sqrt(1 - a*a - b*b)])
~~~

~~~python
a = np.radians(95)                                # 광축에서 95도: z가 음수인 광선
ray = np.array([np.sin(a), 0, np.cos(a)])
k = (-0.02, 0.003, -0.001, 0.0001)
c = (0, 499.8516, 1.4029, -14.4417, 6.0714, -1.8316)
ch, cv = (0, 1, 0, 0, 0.015, 0), (0.002, 0, 0, 1, 0, 0.025)

print("KB     ", kb(ray, 500, 500, 960, 540, k).round(2))
print("F-theta", ftheta(ray, c, 960, 540).round(2))
for deg in (-20, 0, 20):                          # 위 20도, 정면, 아래 20도
    b = np.radians(deg)
    q = np.array([0, np.sin(b), np.cos(b)])
    move = ftheta(windshield(q, ch, cv), c, 960, 540) - ftheta(q, c, 960, 540)
    print(deg, "도: 세로로", move[1].round(2), "px")
~~~

~~~
KB      [1749.76  540.  ]
F-theta [1749.75  540.  ]
-20 도: 세로로 2.51 px
0 도: 세로로 1.0 px
20 도: 세로로 2.5 px
~~~

95도 광선은 $$z$$가 음수인데도 두 모델 모두 픽셀이 나온다. 앞유리는 위 20도와 아래 20도를 모두 아래로 약 2.5픽셀 민다.

---

## 9. 질문과 답

**Q. 어안 카메라에 왜 핀홀 모델을 쓰지 않나요?**

> 핀홀은 픽셀 거리가 f 탄젠트 θ라서 90도에서 무한대가 됩니다. 190도 카메라는 한쪽으로 95도까지 보기 때문에 표현할 수 없습니다. 그래서 거리가 각도에 거의 비례하는 어안 모델을 씁니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. KB 모델을 설명해 주세요.**

> 광축에서 벌어진 각도 θ를 구하고, θ에 1 더하기 k1 θ 제곱부터 k4 θ 8제곱까지를 곱해 왜곡된 각도를 만듭니다. 여기에 초점거리를 곱하고 주점을 더하면 픽셀입니다. 렌즈가 중심 대칭이라 홀수차 항만 남습니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. F-theta는 KB와 무엇이 다른가요?**

> 같은 중심 대칭 어안 렌즈를 다르게 적은 모델입니다. KB는 각도를 왜곡한 뒤 초점거리를 곱하고 F-theta는 0차부터 5차까지의 다항식이 픽셀 거리를 바로 냅니다. 1차 계수 c1이 초점거리 역할을 합니다. 픽셀에서 각도로 돌아가는 다항식을 따로 저장하는 것도 다릅니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. KB를 F-theta로 바꾸려면 어떻게 하나요?**

> 계수를 그대로 옮기면 안 됩니다. KB의 7차, 9차 항이 F-theta에는 없기 때문입니다. KB 곡선에서 각도와 픽셀 거리 쌍을 뽑아 5차 다항식을 다시 맞추고 사용할 각도 전체에서 최대 오차를 확인합니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. 앞유리 모델은 왜 따로 필요한가요?**

> 앞유리는 비스듬하고 휘어 있어서 위와 아래의 왜곡이 다릅니다. 중심 대칭인 렌즈 모델로는 표현할 수 없습니다. 그래서 광선을 가로 각과 세로 각으로 나누고 각각을 2변수 다항식으로 고친 다음 렌즈 모델에 넣습니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. 앞유리까지 넣으면 캘리브레이션에서 무엇이 어려운가요?**

> 값이 서로 섞이는 것이 어렵습니다. 앞유리의 상수항은 카메라 회전과, 1차항은 초점거리와 비슷한 변화를 만듭니다. 그래서 겹치는 항은 고정하거나 다른 정보로 묶고 표적을 영상 위아래와 가장자리까지 고르게 둡니다. 마지막에는 학습에 쓰지 않은 사진으로 검증합니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

**Q. 왜곡 모델은 어떻게 고르나요?**

> 화각과 설치 위치를 먼저 봅니다. 어안이면 KB나 F-theta를 쓰고 결과를 쓸 도구에 맞춥니다. NVIDIA 도구에 넣을 것이면 F-theta입니다. 카메라가 앞유리 뒤에 있고 오차가 위아래로 다르게 남으면 앞유리 모델을 더합니다.
{: .border-start .border-4 .border-primary .ps-3 .my-3}

### 마지막으로 이것만 기억하기

1. KB: **각도를 왜곡하고 초점거리를 곱한다.** 홀수차만 쓴다.
2. F-theta: **다항식이 픽셀 거리를 바로 낸다.** $$c_1$$이 초점거리다.
3. 앞유리: **렌즈 앞에서 광선을 휘게 한다.** 위아래 비대칭을 표현한다.

---

## 참고 자료

- [NVIDIA NCore: Sensor Models](https://nvidia.github.io/ncore/data/sensor_models.html)
- [OpenCV: Fisheye camera model](https://docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html)
- J. Kannala, S. S. Brandt, "A Generic Camera Model and Calibration Method for Conventional, Wide-Angle, and Fish-Eye Lenses", IEEE TPAMI, 2006
