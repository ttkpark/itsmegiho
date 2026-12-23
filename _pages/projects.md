---
title: "프로젝트"
permalink: /projects/
toc: false
---

작업 흐름을 덩어리 단위로 묶었습니다. 각 프로젝트는 **첫 글부터 순서대로** 읽으면 흐름이 이어집니다.

## 1. SFU 실시간 음성 통신 (Android)

- 기간: 2025-03 ~ 2025-05 · 분류 `SFU_project`
- 흐름: 1:1 오디오 연결 → 방(다자) 구조 → 재접속·네트워크 변화 대응 → UI 상태 표시 → 회고와 계획

{% assign ps = site.posts | where_exp: "p", "p.categories contains 'SFU_project'" | sort: "date" %}
<details markdown="1">
<summary>글 {{ ps.size }}개 펼치기</summary>

{% for p in ps %}- {{ p.date | date: "%m-%d" }} [{{ p.title }}]({{ p.url | relative_url }})
{% endfor %}
</details>

## 2. Rust 임베디드 (STM32 → ESP32)

- 기간: 2025-04 ~ 2025-05 · 분류 `rust_project`
- 흐름: 개발 환경 설치 → no_std·첫 Blink → 타이머·인터럽트·UART → Embassy 태스크 → ESP32 강의 노트

{% assign ps = site.posts | where_exp: "p", "p.categories contains 'rust_project'" | sort: "date" %}
<details markdown="1">
<summary>글 {{ ps.size }}개 펼치기</summary>

{% for p in ps %}- {{ p.date | date: "%m-%d" }} [{{ p.title }}]({{ p.url | relative_url }})
{% endfor %}
</details>

## 3. 로봇 논문 노트

- 기간: 2026-12 · 분류 `robotics`

{% assign ps = site.posts | where_exp: "p", "p.categories contains 'robotics'" | sort: "date" %}
{% for p in ps %}- {{ p.date | date: "%m-%d" }} [{{ p.title }}]({{ p.url | relative_url }})
{% endfor %}

## 4. 시행착오 로그

- 막히고, 고치고, 배운 것만 모은 곳입니다. 완성도보다 과정을 봅니다.
- [시행착오 전체 보기](/categories/trial/)

## 5. 기타 기록

- 블로그 일상·초기 글, Fornerds 회의 기록
- 분류: `블로그`, `Fornerds`
