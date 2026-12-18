---
layout: post
title: "이 사이트가 22개 글을 못 보여주고 있었다"
date: 2026-12-18
categories: [trial]
tags: [Jekyll, GitHub-Pages, front-matter]
status: 🌿
---

## 문제
블로그가 구렸다. 글 목록이 비어 보였고, 메뉴의 `태그`는 404였다.

## 시도
1. 글 파일 확인 → `_posts` 74개 중 22개가 `---` front matter 없이 `# 제목`으로 시작.
2. Jekyll은 front matter 없는 파일을 글이 아니라 **정적 파일**로 취급 → 목록·검색에 안 나옴. 에러도 안 난다.
3. 제목은 첫 `#` 헤딩, 분류는 파일명(`Week*`→SFU, 나머지→rust)으로 추정해 일괄 추가.
4. `/tags/` 페이지가 아예 없었음 → `layout: tags` 페이지 추가.

## 배운 것
- Jekyll은 조용히 실패한다. "안 보이면" 먼저 front matter.
- 테마 포크의 `docs/` 18MB가 저장소 대부분이었다. 포크를 가져올 땐 안 쓰는 것부터 지운다.
- 로컬 빌드(`bundle exec jekyll serve`)는 아직 안 돌려봄. 배포 후 확인할 것.
