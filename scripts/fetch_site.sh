#!/bin/sh
mkdir -p /ws/website
if curl -fsSL "https://github.com/GoTo-Diplomarbeit/GoTo-Camp/releases/latest/download/site.zip" -o /tmp/website.zip; then
  rm -rf /ws/website/*
  unzip -o /tmp/website.zip -d /ws/website
else
  echo "Website download failed, keeping existing files"
fi
exec "$@"
