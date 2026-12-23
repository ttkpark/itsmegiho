---
title: "타임라인"
permalink: /wiki/
toc: false
---

날짜순 전체 기록입니다. 괄호 안은 프로젝트이고, 월별로 묶었습니다. 최신 순입니다.

{% assign months = site.posts | group_by_exp: "p", "p.date | date: '%Y-%m'" %}
{% for m in months %}
## {{ m.name }} ({{ m.items.size }})
{% for p in m.items %}{% assign cat = p.categories | first %}- {{ p.date | date: "%m-%d" }} {% if cat == "SFU_project" %}`SFU`{% elsif cat == "rust_project" %}`Rust`{% elsif cat == "robotics" %}`로봇`{% elsif cat == "trial" %}`시행착오`{% else %}`기타`{% endif %} [{{ p.title }}]({{ p.url | relative_url }})
{% endfor %}
{% endfor %}
