---
layout: project
title: "대규모 도시급 항공 GIS 상용 툴 개발"
period: "2025.07 ~ 2026.05"
category: "GIS & Data Pipeline"
tech: "C#(.NET), Python, C++ Interop(Marshalling), WPF, PyInstaller, Cython"
role: "Team Member"
company: "Mobiltech (Indonesia Project)"
order: 1
excerpt: "도시 규모 항공 LiDAR 데이터를 처리하는 상용 GIS 툴. 인도네시아 국가 기본도 사업에 투입되는 모빌테크 ORTHIS의 초기 버전"
---

## 프로젝트 개요 (Overview)
- **프로젝트명**: 대규모 도시급 항공 GIS 상용 툴 개발 (Indonesia Project)
- **기간**: 2025.07 ~ 2026.05
- **역할**: Team Member (C# 파이프라인 설계 및 최적화, 딥러닝 모듈 통합)
- **요약**: 도시 규모 항공 LiDAR 데이터(LAS)를 실시간에 가깝게 다루기 위해 옥트리 구조(COPC) 라이브러리를 도입하고, Python으로 만들어진 바닥 점군 추출과 LOD 자동 모델링 코드를 C#으로 컨버팅
- **기술 (Tech Stack)**: C#(.NET), Python, C++ Interop(Marshalling), winui3, PyInstaller, Cython

## 이후: 인도네시아 국가 기본도 사업으로 이어짐

이 프로젝트에서 개발한 툴은 모빌테크의 AI 지도 제작 소프트웨어 **오르티스(ORTHIS)의 초기 버전**이다. 모빌테크는 2026년 12월 인도네시아 국가 기본도 구축 사업을 수주했고 이 사업에 ORTHIS를 투입한다고 발표했다.

![모빌테크의 인도네시아 국가 기본도 구축 사업 수주 발표 이미지](/assets/images/projects/indonesia_gis/orthis_indonesia_contract.jpg)

**항공기가 LiDAR로 도시를 스캔해 지도와 지형 데이터로 만드는 과정을 표현한 수주 발표 이미지. 출처: [모빌테크 LinkedIn](https://www.linkedin.com/feed/update/urn:li:activity:7541306538813145088)**

| 항목 | 발표 내용 |
|------|-----------|
| 발주 | 인도네시아 지리공간정보청(BIG) |
| 사업 | 도시지역 기본도 구축 사업 중 자바 1권역(Lot 3), 세계은행 차관 사업 |
| 면적 | 23,453㎢ (서울의 약 40배) |
| 결과물 | 항공사진과 LiDAR로 만드는 1:5,000 기본도와 지형, 높이 데이터 |
| ORTHIS의 역할 | 항공사진과 LiDAR를 함께 읽어 건물, 도로, 하천을 자동 추출 |
{: .table}

**내가 참여한 범위**는 2026년 5월까지의 초기 버전 개발이다. 아래에 정리한 COPC 통합, C# 컨버팅, 연구 모듈 패키징이 여기에 해당한다. 수주와 이후 개발은 모빌테크의 성과다.

##  주요 성과 (Key Achievements)
- 도시 항공 LiDAR 데이터의 실시간 처리를 위해 옥트리 구조(COPC) 라이브러리를 도입하고, Python으로 만들어진 바닥 점군 추출과 LOD 자동 모델링 코드를 상용 배포용 C#으로 컨버팅
- **C++ COPC 라이브러리를 C# 마샬링으로 직접 통합**하여 단일 파이프라인 내 대용량 점군 실시간 로드 환경 구축

##  상세 업무 및 기여 (Responsibilities & Contributions)

### 1. 보안 고도화 및 핵심 알고리즘 상용 패키징
- **문제 상황/목표**: 15개 연구 모듈의 소스코드가 배포 시 역컴파일러에 의해 노출될 위험(IP 유출)을 식별, 이를 방지할 상용 수준의 보안 아키텍처 및 통합 배포 체계 구축이 필요함.
- **해결 방안 (Action)**:
  - **자산 선별적 보안(Selective Hardening)**: 알고리즘 로직 13종을 **Cython 바이너리(`.pyd`)**로 변환해 소스 코드가 그대로 노출되지 않게 하고, PyInstaller로 독립 실행형(`.exe`) 환경 구축.
  - **프레임워크 가용성 확보**: PyTorch 등 외부 라이브러리 의존성으로 인해 컴파일이 제한되는 모듈은 안정성을 우선하여 패키징 구조를 최적화하는 이원화 전략 채택.
- **결과 (Result)**: 컴파일 적용 모듈(13종)은 역컴파일 도구로 원본 소스가 그대로 복구되지 않는 수준으로 보호. 15개 이기종 모듈을 단일 빌드 파이프라인으로 통합하여 별도 환경 구축 없이 실행 가능한 상용 수준의 Standalone 패키지 배포 성공.
- Nuitka로도 같은 13개 모듈을 빌드해 봤고, 일부 모듈이 실패한 기록은 [Nuitka를 이용한 Python 프로젝트 보안 배포](/2026/03/01/nuitka-python-deployment.html)에 정리.

### 2. C++ 기반 COPC 라이브러리 C# 마샬링 통합
- **문제 상황/목표**: C++로 작성된 COPC 라이브러리를 C# 상용 파이프라인에서 직접 호출해야 하는 상황.
- **해결 방안 (Action)**: `[DllImport]` 선언 방식 대신 `NativeLibrary.Load()`로 런타임에 DLL을 동적 로드하고, `NativeLibrary.GetExport()`로 함수 포인터를 획득한 뒤 `Marshal.GetDelegateForFunctionPointer<T>()`로 C# 델리게이트로 변환하는 방식 적용. C++ 측이 할당한 포인터 배열(`IntPtr`)은 `Marshal.Copy()`로 C# 관리 배열에 복사 후 `FreePointArrays()`로 명시적 해제하여 메모리 누수 방지.
- **결과 (Result)**: 별도 프로세스 없이 C# 단일 파이프라인 내에서 COPC 기능 직접 호출 가능.

> **[참고] 마샬링이란?**
> C#(관리 코드)과 C++(비관리 코드) 사이에서 데이터 타입과 메모리 레이아웃을 서로 이해할 수 있는 형태로 변환하는 작업. C++은 원시 포인터와 수동 메모리 관리를 사용하고 C#은 GC 기반 관리 메모리를 사용하기 때문에, 두 언어 간 함수 호출 시 이 변환 과정이 필요함.

> **[참고] C# 델리게이트 = 타입 안전한 함수 포인터**
> C++의 `void (*fn)(...)` 함수 포인터와 개념이 동일하다. C++에서 `void*`로 함수 주소를 넘기고 캐스팅해서 호출하는 것처럼, C#에서는 `delegate` 타입을 선언하고 `Marshal.GetDelegateForFunctionPointer<T>()`로 네이티브 함수 주소를 그 타입으로 변환한다. 차이는 C#이 타입을 컴파일 타임에 검증해준다는 것. `NativeLibrary.GetExport()`로 가져온 함수 주소(포인터)를 C#이 안전하게 호출할 수 있는 형태로 감싸는 래퍼가 델리게이트다.

---

## 관련 기술 블로그
- **[Nuitka를 이용한 Python 프로젝트 보안 배포](https://jinwoo-sync.github.io/2026/03/01/nuitka-python-deployment.html)**: 상용 소프트웨어 배포를 위한 소스코드 보안 및 실행 환경 최적화 과정 정리

---

### 부록: 시스템 구동 시연

<div style="display: flex; gap: 20px; justify-content: center; margin: 20px 0; flex-wrap: wrap;">
  <div style="width: 48%; text-align: center;">
    <video width="100%" height="auto" autoplay loop muted playsinline style="border-radius: 8px; box-shadow: 0 4px 12px rgba(0,0,0,0.15);">
      <source src="/assets/videos/projects/indonesia_gis/gis_tool_demo.webm" type="video/webm">
      Your browser does not support the video tag.
    </video>
    <p style="color: #666; font-size: 0.9em; margin-top: 8px;"><i>도시급 항공 데이터 처리 상용 GIS 툴 구동 시연</i></p>
  </div>
  <div style="width: 48%; text-align: center;">
    <video width="100%" height="auto" autoplay loop muted playsinline style="border-radius: 8px; box-shadow: 0 4px 12px rgba(0,0,0,0.15);">
      <source src="/assets/videos/projects/indonesia_gis/COPC_마살량.webm" type="video/webm">
      Your browser does not support the video tag.
    </video>
    <p style="color: #666; font-size: 0.9em; margin-top: 8px;"><i>COPC 마샬링 기반 실시간 점군 스트리밍 시연 — Bounding Box 입력 시 해당 영역 즉시 로드</i></p>
  </div>
</div>
