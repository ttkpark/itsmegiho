---
title: "ReCal-VLA - 월드 모델 속 가상 연습을 '믿을 만큼만' 섞기"
categories: [robotics]
tags: [robotics, VLA, world-model, reinforcement-learning, sample-efficiency]
description: "월드 모델의 순위 예측 정확도에 따라 가상 연습 비중을 조절해 실물 로봇 시도를 72% 줄인 ReCal-VLA(arXiv 2611.41252)를 정리합니다."
---

> 논문: [ReCal-VLA: Sample-Efficient VLA Reinforcement Learning via Replay-Calibrated World-Model Mixing](https://arxiv.org/abs/2611.41252)
> 논문 소개 영상과 초록 기반 학습 노트입니다. 수치는 저자 보고 값입니다.

## 문제
VLA를 강화학습으로 다듬으려면 실제 로봇 시도가 많이 필요하고, 이는 비싸고 느립니다. 영상 생성형 월드 모델 안에서 가상 시도를 하면 싸지만, 월드 모델이 틀리면 정책이 엉뚱하게 학습됩니다.

## 아이디어
- 실제 시도와 월드 모델 시도를 **섞어서** 학습합니다.
- 섞는 비율을 고정하지 않습니다. 월드 모델이 "어느 시도가 더 잘됐는지" **순위**를 실제 결과와 얼마나 맞히는지를 재서(replay calibration), 잘 맞히면 가상 비중을 올리고 자주 틀리면 실제 시도를 더 남깁니다.

## 결과 (저자 보고)
- 과제: 두 팔 로봇의 티셔츠 개기. 정책은 Qwen2.5-VL-3B 기반 flow-matching VLA.
- 10라운드 후 성공률 ReCal-VLA 84%, 고정 비율 혼합 84%. ReCal-VLA는 실제 시도를 고정 혼합 대비 약 45%, 실물 전용 대비 약 72% 줄였습니다.
- 라운드 시간도 약 70분에서 약 40분으로 줄었습니다.

## 내 메모
- 월드 모델의 **절대 품질**이 아니라 **순위 일관성**만 보면 된다는 점이 실용적입니다. 정책 개선에는 "어느 쪽이 낫나"만 필요하기 때문입니다.
- 한계: 검증이 셔츠 개기 한 과제입니다.
