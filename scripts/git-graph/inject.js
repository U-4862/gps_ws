#!/usr/bin/env node
// 把 data.json 注入模板，生成单文件 HTML
const fs = require('fs');
const path = require('path');

const DIR = __dirname;
const OUT = path.join(DIR, 'git-graph.html');

const tpl = fs.readFileSync(path.join(DIR, 'template.html'), 'utf8');
const data = fs.readFileSync(path.join(DIR, 'data.json'), 'utf8');

// 防止数据里出现 </script> 之类破坏标签
const safe = data.replace(/</g, '\\u003c');
if (!tpl.includes('__DATA_JSON__')) throw new Error('template 缺少 __DATA_JSON__ 占位符');

// 标题里的仓库名随 data.json 变化（模板本身保持仓库无关）
const repo = (JSON.parse(data).repo || 'repo');
const html = tpl
  .replace('__DATA_JSON__', safe)
  .replace(/<title>[^<]*<\/title>/, `<title>git graph · ${repo}</title>`);

fs.writeFileSync(OUT, html, 'utf8');
console.log('OK -> ' + OUT + '  (' + (fs.statSync(OUT).size / 1024).toFixed(1) + ' KB)');
