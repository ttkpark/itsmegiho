---
title: "Flow Once, Act Many - 한 번 계산한 flow 벡터를 재사용해 추론 시간 절반 줄이기"
categories: [robotics]
tags: [robotics, flow-policy, inference, real-time, manipulation]
description: "연속 액션 청크에서 flow 벡터를 재사용해 정책 추론 시간을 약 55% 줄인 Flow Once, Act Many(arXiv 2612.04832)를 정리합니다."
---

> 논문: [Flow Once, Act Many: Towards Zero-Step Flow Policies for Robot Manipulation](https://arxiv.org/abs/2612.04832)
> 소개 영상에서는 "O-Flow"로 읽혔지만 검색 결과상 이 논문(0-Flow 계열)으로 보입니다. 소속 등 세부는 확인하지 못했습니다.

## 문제
flow 기반 정책은 액션 청크를 낼 때마다 영상 인코딩과 여러 번의 노이즈 제거 스텝을 새로 계산합니다. 로봇 제어에서는 이 지연이 큽니다.

## 아이디어
- 최근 동작에서 다음 동작으로 가는 **flow 벡터**를 한 번 계산해 저장합니다.
- 다음 청크에서는 최신 로봇 상태로 만든 시작점에 저장한 벡터를 더하기만 합니다. 영상 인코딩도 flow 네트워크 평가도 생략됩니다.
- 이 벡터는 짧은 시간 동안 거의 변하지 않는다는 관찰에 기대며, **학습된 재사용 게이트**가 언제 다시 계산할지 정합니다.

## 결과 (저자 보고)
- 고정 갱신 주기 기준 정책 추론 시간 절감: LIBERO 15개 과제 55.4%, 실물 5개 과제 54.6%, 성공률은 전체 추론과 비슷.
- 한계도 직접 밝힙니다. 이 로봇은 팔이 움직이는 시간이 커서 과제 완료 시간은 그만큼 줄지 않았습니다.

## 내 메모
- 병목이 추론인지 구동인지 먼저 재야 효과가 있는 최적화입니다. 임베디드 쪽 감각으로는 "캐시가 이득인 곳은 hot path뿐"이라는 얘기와 같습니다.
