---
title: "위키 목차"
permalink: /wiki/
toc: false
---

{% assign groups = site.posts | map: "categories" | join: "," | split: "," | uniq | sort %}
{% for c in groups %}{% assign ps = site.posts | where_exp: "p", "p.categories contains c" | sort: "date" %}
## {{ c }} ({{ ps.size }})
{% for p in ps %}- {{ p.date | date: "%m-%d" }} [{{ p.title }}]({{ p.url | relative_url }}){% if p.status %} {{ p.status }}{% endif %}
{% endfor %}
{% endfor %}
