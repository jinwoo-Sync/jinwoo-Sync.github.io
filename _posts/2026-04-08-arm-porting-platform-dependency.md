---
layout: post
title: "x86 → ARM(Jetson Orin) 이식 — 플랫폼 의존성 이슈 분석 및 해결"
tags: [C++, CMake, ARM, Jetson, Cross Compilation, GPIO, ELF]
---

MMS 소프트웨어를 x86에서 Jetson Orin Nano(aarch64)로 이식하며 마주친 플랫폼 의존성 이슈 두 가지를 정리한다.

---

## 케이스 1 — GPIO 라이브러리 플랫폼 의존성

기존 트리거는 SC400 보드(USB 시리얼)만 지원했는데, Jetson에서는 GPIO 핀을 직접 써야 했다. 문제는 `libJetsonGPIO.so`가 Jetson에만 존재해서, 그냥 링크하면 x86 빌드가 깨진다는 것이었다.

**해결**: cmake에서 라이브러리 존재 여부로 플래그를 자동 결정하고, 소스에서 `#ifdef`로 분리.

```cmake
if(EXISTS "/usr/local/lib/libJetsonGPIO.so")
    target_compile_definitions(${PROJECT_NAME} PUBLIC EN_JECSONS=1)
    target_link_libraries(${PROJECT_NAME} PUBLIC /usr/local/lib/libJetsonGPIO.so)
endif()
```

```cpp
#ifdef EN_JECSONS
#include <JetsonGPIO.h>
void OrinNano::start() { GPIO::setmode(GPIO::BCM); ... }
#endif
```

런타임 구현체 선택은 팩토리 패턴으로 처리해 상위 레이어는 플랫폼을 몰라도 된다.

---

## 케이스 2 — Xsens(GNSS/INS) SDK: 다른 아키텍처의 .so를 불러옴

Xsens SDK가 `lib_x64` / `lib_arm` 바이너리를 별도 제공하는데, 기존 CMake가 `lib_x64`를 하드코딩했다. 그래서 Jetson(aarch64) 빌드가 x86-64용 `libxscontroller.so`를 가리켜, 링크 단계에서 실패했다(실행 폴더로 복사하는 라이브러리도 x86용이었다).

라이브러리가 어느 아키텍처용인지는 `file`이나 `readelf -h`로 바로 확인할 수 있다.

```
$ file xsens/lib_x64/libxscontroller.so   # "x86-64"로 나옴
$ file xsens/lib_arm/libxscontroller.so   # "ARM aarch64"로 나옴
$ uname -m                                # Jetson은 aarch64
```

참고로 `wrong ELF class` 오류는 32비트와 64비트(ELFCLASS32, ELFCLASS64)가 섞였을 때 나오는 메시지다. x86-64와 aarch64는 둘 다 64비트라 클래스는 같고 아키텍처(`e_machine`)가 다르기 때문에, 이 경우에는 링커가 `file in wrong format`, `skipping incompatible` 같은 메시지를 낸다.

**해결**: `ARCH_FLAGS`(`CMAKE_SYSTEM_PROCESSOR`를 보고 정한 값. x86-64면 `-m64`, ARM이면 `arm`/`aarch64`)로 경로 분기.

```cmake
if(ARCH_FLAGS MATCHES "-m64")
    find_library(XSENS_CONT xscontroller HINTS xsens/lib_x64)
    file(COPY "xsens/lib_x64/libxscontroller.so" DESTINATION ${CMAKE_RUNTIME_OUTPUT_DIRECTORY})
elseif(ARCH_FLAGS MATCHES "arm|aarch64")
    find_library(XSENS_CONT xscontroller HINTS xsens/lib_arm)
    file(COPY "xsens/lib_arm/libxscontroller.so" DESTINATION ${CMAKE_RUNTIME_OUTPUT_DIRECTORY})
endif()
```

