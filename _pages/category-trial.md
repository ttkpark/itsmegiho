---
title: "시행착오 로그"
layout: categories
permalink: /categories/trial/
taxonomy: trial
author_profile: false
---
{% assign ps = site.posts | where_exp: "item", "item.categories contains 'trial'" %}
{% for post in ps %}
  {% include archive-single.html %}
{% endfor %}
