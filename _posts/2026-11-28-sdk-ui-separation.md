---
layout: post
title: "SDK와 UI를 나누는 하나의 원칙: C++ 로깅 툴, C# SVM 도구, epoll 서버, 그리고 지금"
tags: [C++, C#, Architecture, Callback, CMake, Unit Test]
---

회사와 언어가 바뀌어도 나는 같은 순서로 코드를 키워 왔다. **코어(SDK)는 UI를 모르게 만들고, 작은 모듈을 혼자 빌드하고 시험한 뒤 UI에 붙인다.** 이 글은 모빌테크의 C++ 로깅 툴, 현대자동차 SVM 검증 도구(C#), Controller–Agent 서버 과제, 그리고 지금 하는 개인 프로젝트에서 이 원칙이 어떻게 구현됐는지 정리한 것이다.

---

## 1. 원칙 세 가지

1. **코어는 UI 타입을 include하지 않는다.** 둘 사이 연결은 콜백(함수 + `void*` 사용자 데이터) 하나, 또는 Get/Set 데이터 접근 하나뿐이다.
2. **모듈마다 단독 빌드 진입점과 UI 없는 실행 파일을 둔다.** CLI 예제나 단위 테스트로 모듈이 혼자 도는 것을 먼저 확인한다.
3. **모듈이 혼자 돌면 UI에 붙이고, 같은 모듈을 다른 앱이 다시 쓴다.**

```
작은 모듈 → 단독 CMake 빌드 → CLI 예제 / 단위 테스트 → UI에 붙여 통합 → 다른 앱에서 재사용
    ↑                                                                    │
    └────────────── 문제가 나오면 모듈 단위로 돌아가서 고친다 ─────────────┘
```

---

## 2. C++ 로깅 툴 (모빌테크): 함수와 `void*` 사용자 데이터

MMS 장비의 카메라, LiDAR, GNSS, Radar SDK를 로깅 코어 모듈 하나로 묶었다. 이 구조는 팀장님과 함께 잡았고, 이후 이 위에 카메라 SDK와 장비를 붙이는 일을 가장 많이 했다.

코어 모듈의 콜백은 "함수 + `const void*` 사용자 데이터" 한 쌍이다. 코어는 이 포인터가 무엇인지 모른다.

```cpp
// 코어 모듈 (CameraModule.h)
typedef std::function<void(class EventImageCallback* pImage, const void* pCallbackData)> CAMERA_CALLBACK;
virtual void SetCameraCallback(int id, CAMERA_CALLBACK callbackFn = 0, const void* pCallbackData = 0);

// Radar는 C 함수 포인터 그대로
typedef void (*RadarCallback)(const uint32_t size, const RadarPt_mt* pt, const double Timestamp, const void* user);
```

Qt 로깅 툴은 자기 객체를 `void*`로만 넘긴다. UI 없는 CLI 예제도 똑같은 API를 쓴다.

```cpp
// Qt 로깅 툴
m_camera[k].first->SetCameraCallback(index, DeviceCallback::CameraCallback, &camera);

// UI 없는 CLI 예제 (Example/Camera)
cam->SetCameraCallback(i, ImageCallback0_, (void*)vecStr[i]);
```

카메라 SDK는 장비마다 `.so`로 나누고, 각 `.so`는 `extern "C" CameraModule* create();` 하나만 내보낸다. ModuleLoder가 `dlopen()`으로 열고 `dlsym(handle, "create")`로 찾는다. `extern "C"`를 쓰는 이유는 C++ 이름 맹글링 없이 문자열 "create"로 찾기 위해서다.

모듈마다 코어 모듈 하나만 링크하는 CLI 예제(카메라, LiDAR 온라인, LiDAR 오프라인 pcap 재생, IPC, 소켓 이벤트)를 두어, UI 없이 센서 연결부터 저장까지 확인했다. 빌드는 계층형 CMake로 전체, 코어 모듈만, 앱 하나만 따로 할 수 있다([계층형 CMake 빌드](/2026/04/08/cmake-hierarchical-build.html)).

이 구조 덕분에 된 것:
- 카메라 SDK 12종, LiDAR 5사를 사내 앱 5종이 같은 코어 모듈로 공유
- UI를 걷어내고 동기화 모듈만 붙인 **터미널 로깅 툴을 하루 만에** 만들어 바로 납품 준비
- x86에서 Jetson Orin으로 옮길 때 고친 곳이 카메라 모듈의 조건부 컴파일, SLAM 모듈의 ROS 의존성 같은 모듈 쪽에 모임

---

## 3. C# SVM 검증 도구 (현대자동차): 화면은 데이터 계층의 Get/Set으로만

현대자동차 SVM 튜닝, 검증 도구(C# WPF)에서는 화면이 데이터 객체를 직접 잡지 않게 했다. 화면은 데이터 매니저를 거쳐서만 값을 읽고 쓰고, 화면 사이는 메시지 키로만 서로 알린다. 웹 화면이 API를 불러 데이터를 꺼내 쓰는 것과 같은 모양이다.

납품 코드라 실제 코드 대신 모양만 적는다.

```csharp
// 의사 코드 (실제 납품 코드 아님)
var view = viewDataStore.Get(currentIndex);      // 화면은 데이터 계층에서 꺼내 쓴다
view.SetCameraParameter(position, parameter);   // 수정도 반드시 데이터 계층을 거친다
events.Publish(EventKey.ViewChanged, currentIndex);   // 다른 화면에는 키로만 알린다
```

이 덕분에 뷰 튜닝, 법규와 주차 시나리오 시뮬레이터, 정량 평가를 한 도구로 묶어도 화면끼리 서로 참조하지 않았고, 작업 시간이 85~90% 줄었다. 아쉬운 점도 있었다. 화면 코드(code-behind)가 ViewModel 역할까지 맡아 커졌고, 데이터 매니저가 싱글턴이라 모듈을 따로 떼어 시험하기 어려웠다. 이 점은 아래 5절에서 고쳤다.

---

## 4. Controller–Agent 서버 과제: 라이브러리가 구현부를 모르게

epoll 기반 Controller와 Agent가 TCP로 메시지를 주고받는 과제에서는, 프레임 재조립 라이브러리(`SvStreamBuffer`)가 실제 처리 코드를 전혀 모르게 했다.

```cpp
// 라이브러리 (stream_buffer.h): 함수 포인터와 void*만 안다
typedef void (*FrameCallback)(const Frame* frame, void* pUser);
SvStreamBuffer(IProtocol& protocol, FrameCallback onFrame, void* pUser, size_t capacity = 65536);
// 프레임이 다 모이면: m_onFrame(&outFrame, m_pUser);

// 인터페이스 (iframe_handler.h): static 다리 함수가 void*를 인터페이스로 되돌린다
static void onFrame(const Frame* frame, void* pUser) {
    IFrameHandler* handler = (IFrameHandler*)pUser;
    handler->dispatch(*frame);
}
```

`onFrame`이 `static`인 이유는 함수 포인터로 등록하려면 `this`가 없어야 하기 때문이고, `void* pUser`가 `this` 역할을 대신한다. Controller와 Agent는 각자 `IFrameHandler`를 상속한 구현체를 넘기기만 한다(의존성 역전).

공용 라이브러리는 별도 git 저장소(submodule)로 떼어 냈고, CMake는 `SV_ALL` 가드로 두 진입점을 둔다. 루트에서 빌드하면 전체가, `src/libs`에서 빌드하면 라이브러리와 단위 테스트(gtest 4파일 11개)만 빌드된다.

---

## 5. 지금 (개인 프로젝트 new_replica): 같은 원칙을 더 엄격하게

replicapackage의 추출 툴과 캘리브레이션 툴을 다시 설계하는 개인 프로젝트에서는 같은 원칙을 더 엄격하게 적용하고 있다.

- 화면은 View, ViewModel, Model로 나누고, 계산은 별도 SDK(TensorGraphX)에 둔다. ViewModel은 core 포트(인터페이스)만 부르고, SDK는 정해진 계층에서만 부른다.
- 싱글턴 데이터 매니저 대신, 서비스를 `main()`에서 만들어 생성자로 주입한다. 3절에서 겪은 "따로 떼어 시험하기 어려움"을 고친 것이다.
- C API로 넘기는 콜백은 여전히 "함수 포인터 + `void* user`"이고, 콜백 안에서 던진 예외가 C 쪽으로 새지 않도록 감싸는 가드를 한 곳에만 둔다.
- SDK는 단위 테스트를 로컬 CI로 돌린다(2026-11-19 기준 429개).

---

## 6. 이 구조의 대가

- **`void*`에는 타입 안전성이 없다.** 잘못된 객체를 넘겨도 컴파일러가 막지 못한다. 그래서 등록하는 곳과 꺼내 쓰는 곳을 한 쌍으로만 둔다.
- **넘긴 객체의 수명은 호출하는 쪽 책임이다.** 콜백을 먼저 해제한 뒤 객체를 없애야 한다.
- **Get/Set 코드가 늘어난다.** 대신 화면과 데이터 사이 경계가 눈에 보인다.
- **싱글턴 매니저는 시험을 어렵게 한다.** 그래서 지금은 생성자 주입으로 바꿨다.

---

## 정리

| | C++ 로깅 툴 (모빌테크) | C# SVM 도구 (현대자동차) | Controller–Agent 서버 과제 | new_replica (개인) |
|--|--|--|--|--|
| 코어가 UI를 모르게 하는 방법 | 함수 + `const void*` 콜백, `extern "C"` 플러그인 | 데이터 매니저 Get/Set, 메시지 키 | 함수 포인터 + `void*`, 인터페이스 주입 | core 포트, 생성자 주입 |
| 단독 빌드 | 전체, 코어 모듈, 앱 하나 | 솔루션 단위 | 전체, libs 단독 (`SV_ALL`) | 전체, SDK 단독 |
| UI 없이 검증 | 모듈별 CLI 예제 5종 | Python 검증 스크립트 | gtest 11개 | 단위 테스트 429개 |
| 결과 | SDK 12종과 LiDAR 5사를 앱 5종이 공유, 터미널 툴 하루 | 작업 시간 85~90% 단축 | 시연 시나리오 51개 동작 | 진행 중 |

관련 글: [계층형 CMake 빌드](/2026/04/08/cmake-hierarchical-build.html), [Replica 프로젝트](/projects/replica/)
