---
layout: project
title: "LiDAR SLAM 기반 도로 컬러맵과 3DGS 복원"
period: "2026.11 ~ 진행 중"
category: "3D Reconstruction"
tech: "C++, Python, GLIM, 3DGS, Brush, Docker"
role: "Personal Project"
thumbnail: /assets/images/projects/slam_3dgs/colormap_oblique.jpg
order: 1
excerpt: "차량 LiDAR와 카메라 녹화로 도로 컬러맵을 만들고, GLIM이 구한 포즈로 3DGS 장면을 학습해 사진처럼 렌더링한 프로젝트"
---

## 프로젝트 개요 (Overview)
- **프로젝트명**: LiDAR SLAM 기반 도로 컬러맵과 3DGS 복원
- **기간**: 2026.11 ~ 진행 중
- **역할**: 개인 프로젝트 (센서 동기 추출, SLAM 연동, 컬러맵 생성, COLMAP 변환, 3DGS 학습과 평가)
- **기술 (Tech Stack)**: C++, Python, GLIM, COLMAP 형식, 3D Gaussian Splatting, Brush(Rust, WebGPU/Metal), Docker

차량으로 한 번 달리며 녹화한 LiDAR와 카메라 데이터로 컬러 포인트클라우드 지도와 3DGS(3D Gaussian Splatting, 장면을 수백만 개의 반투명 타원체로 표현해 사진처럼 렌더링하는 방식) 장면을 만드는 프로젝트. 사진만으로 카메라 위치를 추정하는 단계(SfM) 대신, LiDAR SLAM인 GLIM이 구한 궤적을 카메라 포즈로 사용한다.

**맨 위 그림: GLIM 포즈로 만든 컬러맵(약 101만 점). 파란 선이 추정한 주행 궤적 110m**

## 주요 결과 (Key Results)
- 주행 궤적 **110m** 구간을 컬러맵과 3DGS 두 가지로 복원
- 학습에 쓰지 않은 사진 기준 **PSNR 24.50, SSIM 0.770**
- NVIDIA GPU 없이 **MacBook(Apple M5 Max)에서 3DGS 학습 581초**

## 처리 과정 (Pipeline)

| 단계 | 입력 | 하는 일 | 출력 |
|------|------|---------|------|
| 1. 동기 추출 | 주행 녹화 | 카메라와 LiDAR를 같은 시간축으로 정렬하고 렌즈 왜곡 보정 | 이미지, LiDAR 스캔 |
| 2. SLAM (GLIM) | LiDAR, IMU | 궤적 추정과 지도 생성 | 포즈 268개, 포인트클라우드 지도 |
| 3. 컬러맵 | 지도, 이미지, 포즈 | 지도 점을 카메라에 투영해 색 입히기 | 컬러 점 1,016,185개 |
| 4. COLMAP 변환 | 포즈, 캘리브레이션 | 촬영 시각에 맞춰 궤적을 보간하고 LiDAR-카메라 외부 파라미터를 적용 | 이미지 801장의 카메라 포즈 |
| 5. 3DGS 학습 (Brush) | 이미지, 포즈, 컬러맵 | 컬러맵을 초기값으로 가우시안 최적화 | 가우시안 250만 개 |
{: .table}

## 같은 시점에서 비교

![원본 사진, GLIM 컬러맵, 3DGS 렌더링 비교](/assets/images/projects/slam_3dgs/comparison.jpg)

**왼쪽부터 원본 사진, 컬러맵, 3DGS 렌더링. 두 장면 모두 3DGS 학습에서 뺀 사진의 시점**

컬러맵은 점마다 실제 거리가 있어 위치와 길이를 재는 데 맞고 3DGS는 점 사이 빈 곳까지 채워 사진에 가까운 화면을 만든다. 두 결과가 같은 포즈를 쓰므로 좌표계도 같다.

![원본 사진과 3DGS 렌더링](/assets/images/projects/slam_3dgs/photo_vs_3dgs.jpg)

## 학습 결과
카메라 3대, 이미지 801장을 가로 960픽셀로 줄여 학습하고 8장 중 1장은 학습에서 빼 평가에만 사용.

| 학습 횟수 | PSNR (dB) | SSIM |
|-----------|-----------|------|
| 5,000 | 22.95 | 0.739 |
| 10,000 | 24.08 | 0.761 |
| 15,000 | **24.50** | **0.770** |
{: .table}

## 한계와 다음 단계

![Brush 뷰어에서 연 3DGS 장면](/assets/images/projects/slam_3dgs/brush_viewer.jpg)

**Brush 뷰어 화면. 오른쪽 작은 사진에 찍힌 범위를 벗어나면 화면이 뭉개진다**

- **촬영 경로 밖 시점**: 평가 사진은 모두 주행 경로 위에 있어 차선을 옮긴 것처럼 경로를 벗어난 시점의 화질은 아직 재지 않음
- **자차 보닛**: 보닛이 찍힌 카메라가 있어 컬러맵 도로 일부가 검게 칠해지고 3DGS에도 번짐. 마스크로 제외할 예정
- **먼 배경**: 하늘과 먼 건물은 LiDAR 점이 없어 흐리게 복원됨
- **포즈 정확도의 영향**: 정답 궤적이 있는 데이터에서 GLIM 포즈와 정답 포즈로 각각 학습해 화질 차이를 비교할 예정

이미지 속 번호판과 간판은 가림 처리.

## 사용한 오픈소스
- [GLIM](https://github.com/koide3/glim): LiDAR-IMU SLAM
- [Brush](https://github.com/ArthurBrussee/brush): 3DGS 학습과 뷰어
