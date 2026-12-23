---
layout: single
title: "Giho's Wiki"
permalink: /
author_profile: true
toc: false
---

박기호(Giho Park)가 공부하고 만든 것을 기록하는 곳입니다. 잘 된 결과보다 **막히고, 고치고, 다시 해 본 과정**을 남깁니다. 틀린 글도 지우지 않고 상태만 바꿉니다.

## 여기서 시작하기

- [프로젝트별로 보기](/projects/): 무엇을 했는지 작업 덩어리로
- [날짜순 타임라인](/wiki/): 언제 무엇을 했는지 월별로
- [시행착오 로그](/categories/trial/): 막혔던 기록만 모아서

## 최근 글

{% for post in site.posts limit:8 %}
- {{ post.date | date: "%Y-%m-%d" }} · [{{ post.title }}]({{ post.url | relative_url }}){% if post.status %} {{ post.status }}{% endif %}
{% endfor %}

## 글 상태 표시

| 표시 | 뜻 |
|---|---|
| 🌱 | 막 적은 메모, 틀릴 수 있음 |
| 🌿 | 한 번 이상 고쳐 씀 |
| 🌳 | 믿어도 되는 정리 |
