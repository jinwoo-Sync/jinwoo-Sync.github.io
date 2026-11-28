---
layout: post
title: "ASAN·TSan·UBSan·clang-tidy로 발견한 실제 버그 사례"
tags: [C++, Sanitizer, ASAN, TSan, UBSan, clang-tidy, ARM]
---

실제 개발 중 Redmine에 기록한 이슈를 기반으로, 정적/동적 분석 도구(ASAN·TSan·UBSan·clang-tidy)를 활용한 SW 품질 관리 사례를 정리한다.

---

## 도구 개요

| 도구 | 어떤 문제를 해결하는가 |
|------|----------------------|
| **ASAN** (AddressSanitizer) | 메모리를 잘못 쓰는 문제 — 버퍼 오버플로우, 해제된 메모리 접근(UAF), `delete`/`delete[]` 불일치처럼 **메모리 경계·수명을 위반**할 때 쓴다 |
| **TSan** (ThreadSanitizer) | 멀티스레드 환경에서 **두 스레드가 같은 변수를 동시에 읽고 쓰는** 데이터 레이스를 잡을 때 쓴다 |
| **UBSan** (UndefinedBehaviorSanitizer) | C++ 표준이 "결과를 보장하지 않는다"고 명시한 **정의되지 않은 동작** — 메모리 정렬 위반, 정수 오버플로우, 잘못된 다운캐스트 등을 잡을 때 쓴다 |
| **clang-tidy** | 런타임 전에 소스 코드를 분석해 **코드 패턴 수준의 설계 결함** — 위험한 캐스트, API 불일치, 명명 규칙 위반 등을 빌드 단계에서 차단할 때 쓴다 |

---

## 1. ASAN — `delete` vs `delete[]` 불일치

> 빌드 플래그: `-fsanitize=address -fno-omit-frame-pointer`

| 항목 | 내용 |
|------|------|
| **문제** | `new uint8_t[size]`로 배열 할당 후 `delete`(스칼라)로 해제 → UB |
| **탐지** | ASAN — `alloc-dealloc-mismatch` |
| **파일** | `CoreModule/src/util/UtilSaveQueue.h` |

```cpp
// 이전: 배열을 스칼라 delete로 해제
data = new uint8_t[size];
delete data;       // ← UB

// 이후
delete[] data;     // 올바른 배열 해제
```

`delete`/`delete[]` 불일치는 UB라서 당장 증상이 없어도 언제든 크래시로 이어질 수 있다. 소멸자가 있는 타입이면 배열 앞에 붙는 개수 정보(배열 쿠키)가 어긋나 힙이 깨지고, 전혀 무관한 위치에서 크래시가 터지기도 한다. 증상만으로는 원인을 찾기 어려워서, ASAN의 `alloc-dealloc-mismatch` 검사가 바로 짚어 주는 것이 크다.

---

## 2. TSan — 멀티스레드 공유 변수 보호 누락

> 빌드 플래그: `-fsanitize=thread`

| 항목 | 내용 |
|------|------|
| **문제** | GPIO 트리거 클래스에서 두 스레드가 `mutex`/`atomic` 없이 공유 변수 동시 접근 |
| **탐지** | TSan — `WARNING: ThreadSanitizer: data race` (`m_running`, `m_triggerTime` 접근) |
| **파일** | `CoreModule/src/trigger/OrinNano.h` |

```cpp
// 이전: 보호 없는 공유 변수
bool   m_running;      // 스레드 종료 플래그 — atomic 아님
double m_triggerTime;  // 트리거 시간 — mutex 없음

// 이후
std::atomic<bool>   m_running{false};
std::atomic<double> m_triggerTime{-1.0};
```

기존 SC400, CameraEconRoute 클래스는 동일 패턴에서 `mutex`/`atomic`을 올바르게 쓰고 있었는데, ARM 포팅 시 빠르게 작성한 OrinNano에만 누락됐다.

---

## 3. UBSan — 두 가지 사례

> 빌드 플래그: `-fsanitize=undefined`

### 3-1. printf 포맷 스트링 불일치

| 항목 | 내용 |
|------|------|
| **문제** | `double` 변수를 `%ld`(long int)로 출력 → UB, 쓰레기값 출력 |
| **탐지** | 컴파일러 `-Wformat` 경고 (`-Wall`에 포함). UBSan은 포맷 문자열을 검사하지 않는다 |
| **파일** | `CoreModule/src/trigger/OrinNano.cpp` |

```cpp
// 이전: 타입 불일치
printf("m_triggerTime = %ld\n", m_triggerTime);  // double을 %ld로 → UB

// 이후
printf("m_triggerTime = %f\n", m_triggerTime);
```

x86-64(System V)와 ARM64 모두 가변 인자로 넘긴 `double`은 **부동소수점 레지스터**(x86-64는 XMM, ARM64는 V 레지스터)로, 정수는 **범용 레지스터**로 전달된다. `%ld`는 범용 레지스터를 읽기 때문에 두 플랫폼 모두 관계없는 값이 찍히는 UB다. 이 문제는 UBSan이 아니라 컴파일러의 `-Wformat` 경고로 잡힌다.

| | x86-64 | ARM64 |
|--|--|--|
| `double` 전달 위치 | XMM 레지스터 | V 레지스터 |
| `%ld`가 읽는 위치 | 범용 레지스터 | 범용 레지스터 |
| 결과 | 쓰레기값 (UB) | 쓰레기값 (UB) |

---

### 3-2. Eigen 메모리 정렬 위반 (ARM 포팅)

| 항목 | 내용 |
|------|------|
| **문제** | ARM 빌드로 옮기자 캘리브레이션 로드 시점에 Eigen 정렬 assert로 즉시 abort |
| **원인** | Eigen의 고정 크기 벡터화 타입(`Quaterniond` 등)을 멤버로 둔 구조체를 일반 `new`와 `std::vector` 기본 allocator로 할당. C++17 이전의 `new`는 타입이 요구하는 확장 정렬을 보장하지 않아서, Eigen이 요구하는 정렬(SSE, NEON 16바이트, AVX 빌드 32바이트)이 깨질 수 있음 |
| **탐지** | Eigen의 unaligned array assert, UBSan `-fsanitize=alignment`의 정렬 위반 보고 |
| **파일** | `CoreModule/src/io/Mt_format.h` |

```cpp
// 이전: 정렬 매크로 없음
struct CalibLidarCamera {
    Eigen::Matrix<double,3,1> translationMatrix;  // 24바이트, 벡터화 대상 아님
    Eigen::Quaterniond quaternion;                 // 벡터화 대상: 16바이트(AVX 빌드는 32바이트) 정렬 요구
};
std::vector<CalibLidarCamera> m_vecCalib;         // 일반 allocator: 정렬 보장 없음

// 이후
struct CalibLidarCamera {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW               // new를 정렬 보장 버전으로 오버로드
    Eigen::Matrix<double,3,1> translationMatrix;
    Eigen::Quaterniond quaternion;
};
std::vector<CalibLidarCamera,
    Eigen::aligned_allocator<CalibLidarCamera>> m_vecCalib;
```

x86 빌드에서는 이 문제가 드러나지 않았다. 할당기가 우연히 정렬된 주소를 돌려줬거나 벡터화 설정이 달랐기 때문일 가능성이 크고, 보장되지 않은 동작에 기대고 있었던 셈이다. Eigen이 요구하는 정렬은 컴파일 옵션(벡터화, AVX 여부)과 플랫폼에 따라 달라지므로 "x86에서 됐다"는 근거가 되지 않는다.

Eigen 문서가 권하는 대로 구조체에 `EIGEN_MAKE_ALIGNED_OPERATOR_NEW`를 넣고 컨테이너에는 `Eigen::aligned_allocator`를 써서 해결했다. 참고로 C++17부터는 타입의 정렬을 지키는 `new`(aligned new)가 표준이라, Eigen 3.4 이상을 C++17로 빌드하면 이 매크로 없이도 정렬이 보장된다.

---

## 4. clang-tidy — `struct timespec` 혼용 제거

| 항목 | 내용 |
|------|------|
| **문제** | 시간 값이 `struct timespec`과 정수 나노초로 섞여 있어, 변환할 때마다 초와 나노초를 따로 계산하는 코드가 반복되고 실수가 생기기 쉬움 |
| **탐지** | clang-tidy 경고를 정리하다 발견한 시간 타입 혼용 |
| **범위** | 16개 파일 일괄 변경 |

```cpp
// 이전: struct timespec 혼용
struct timespec now = UtilTime::GetTime(true);
double diff = (a.tv_sec - b.tv_sec) + (double)(a.tv_nsec - b.tv_nsec) * 1e-9;

// 이후: uint64_t 나노초 단일 값으로 통일
uint64_t now = UtilTime::get(true);
int64_t diffNs = static_cast<int64_t>(a) - static_cast<int64_t>(b);  // 차이는 부호가 있어야 함
double diff = diffNs * 1e-9;
```

`uint64_t` 나노초 하나로 통일하면 IPC 패킷에 넣는 시간 필드도 8바이트 하나로 고정된다. 다만 x86-64와 AArch64 리눅스에서는 `timespec` 자체가 둘 다 16바이트라, 이번 포팅에서 레이아웃이 실제로 달라진 것은 아니다(32비트 ARM에서는 달라진다). 두 시각의 차이는 음수가 될 수 있으므로 `uint64_t`끼리 바로 빼지 않고 `int64_t`로 계산한다.

---

## 도구별 특성 요약

| 도구 | 탐지 범주 | 한계 |
|------|-----------|------|
| **ASAN** | 힙/스택 버퍼 오버플로우, UAF, delete/delete[] 불일치 | 스레드 레이스·UB는 탐지 불가 |
| **TSan** | 멀티스레드 데이터 레이스 | 메모리 오류·UB 탐지 불가 |
| **UBSan** | 정렬 위반, 정수 오버플로우, 다운캐스트 UB | 설계 결함, 레이스 탐지 불가 |
| **clang-tidy** | 코드 품질·API 불일치·캐스트 패턴 | 런타임 동작은 탐지 불가 |

각 도구가 탐지하는 범주가 겹치지 않기 때문에 조합해서 사용해야 한다.
