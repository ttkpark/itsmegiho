---
layout: single
title: "구린 감각 탐색 위키"
permalink: /
author_profile: true
toc: false
---

잘 만든 결과물보다 **어떻게 구렸고, 뭘 시도했고, 뭘 알게 됐는지**를 남기는 곳입니다.
완성도는 나중 문제. 틀린 것도 지우지 않고 `상태`만 바꿉니다.

## 어디서부터 볼까

- [전체 목차 (위키)](/wiki/): 모든 글을 분류별로
- [시행착오 로그](/categories/trial/): 막히고, 고치고, 배운 순서대로
- [태그](/tags/) · 위 검색(🔍)으로 본문 전체 검색

## 글의 상태

| 표시 | 뜻 |
|---|---|
| 🌱 seedling | 막 적은 메모, 틀릴 수 있음 |
| 🌿 growing | 한 번 이상 고쳐 씀 |
| 🌳 evergreen | 믿어도 되는 정리 |

## 최근 글

{% for post in site.posts limit:8 %}
- {{ post.date | date: "%Y-%m-%d" }} · [{{ post.title }}]({{ post.url | relative_url }}){% if post.status %} {{ post.status }}{% endif %}
{% endfor %}
