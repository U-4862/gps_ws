#!/usr/bin/env node
// 生成 git graph 数据（JSON），供前端页面内联使用
const { execFileSync } = require('child_process');
const fs = require('fs');
const path = require('path');

// 默认分析本脚本所在仓库根目录（scripts/git-graph/../..）；
// 也可用 `node gen-data.js /path/to/repo` 或环境变量 GIT_GRAPH_REPO 指定其它仓库
const REPO = path.resolve(process.argv[2] || process.env.GIT_GRAPH_REPO || path.join(__dirname, '../..'));
const OUT = path.join(__dirname, 'data.json');

function git(...args) {
  return execFileSync('git', ['-c', 'core.quotePath=false', ...args], {
    cwd: REPO,
    maxBuffer: 64 * 1024 * 1024,
  }).toString('utf8');
}

const F = '\x1f';
const R = '\x1e';

// 1. 提交（拓扑序：子在前，父在后）
const raw = git(
  'log', '--all', '--topo-order', '--decorate=full',
  `--pretty=format:%H${F}%P${F}%an${F}%ae${F}%aI${F}%s${F}%D${F}%b${R}`
);

const records = raw.split(R).map((s) => s.replace(/^\n+/, '')).filter(Boolean);

function parseRefs(dec) {
  if (!dec) return [];
  return dec.split(', ').map((token) => {
    if (token.startsWith('HEAD -> ')) {
      const name = token.slice(8).replace(/^refs\/heads\//, '');
      return { kind: 'head', name };
    }
    if (token === 'HEAD') return { kind: 'head', name: 'HEAD' };
    token = token.replace(/^refs\/heads\//, '').replace(/^refs\/remotes\//, '');
    if (token.startsWith('tag: refs/tags/')) {
      return { kind: 'tag', name: token.slice(15) };
    }
    if (token.startsWith('tag: ')) return { kind: 'tag', name: token.slice(5) };
    if (token.startsWith('origin/')) return { kind: 'remote', name: token };
    return { kind: 'branch', name: token };
  });
}

const commits = [];

for (const rec of records) {
  const [sha, parentsRaw, author, email, date, subject, dec, body] = rec.split(F);
  const parents = parentsRaw ? parentsRaw.split(' ') : [];
  const isMerge = parents.length > 1;

  // 每个提交相对「第一个父提交」的变更（合并提交也给出合并进来的内容）
  let nameStatus = '';
  let numstat = '';
  try {
    if (isMerge && parents[0]) {
      const base = parents[0];
      nameStatus = git('diff', '--name-status', '--no-renames', base, sha);
      numstat = git('diff', '--numstat', '--no-renames', base, sha);
    } else {
      nameStatus = git('show', '--name-status', '--format=', '--no-renames', sha);
      numstat = git('show', '--numstat', '--format=', '--no-renames', sha);
    }
  } catch (e) {
    /* 空提交等忽略 */
  }

  const lineStat = new Map();
  for (const line of numstat.split('\n')) {
    if (!line.trim()) continue;
    const parts = line.split('\t');
    const ins = parts[0] === '-' ? null : parseInt(parts[0], 10);
    const del = parts[1] === '-' ? null : parseInt(parts[1], 10);
    lineStat.set(parts.slice(2).join('\t'), { ins, del });
  }

  const files = [];
  for (const line of nameStatus.split('\n')) {
    if (!line.trim()) continue;
    const parts = line.split('\t');
    if (parts.length < 2) continue;
    const filePath = parts.slice(1).join('\t');
    const s = lineStat.get(filePath) || { ins: null, del: null };
    files.push({ status: parts[0][0], path: filePath, ins: s.ins, del: s.del });
  }

  let insertions = 0;
  let deletions = 0;
  for (const v of lineStat.values()) {
    if (v.ins != null) insertions += v.ins;
    if (v.del != null) deletions += v.del;
  }

  commits.push({
    sha,
    short: sha.slice(0, 7),
    parents,
    author: author || '',
    email: email || '',
    date: date || '',
    subject: subject || '',
    body: body ? body.trim() : '',
    refs: parseRefs(dec),
    isMerge,
    stats: { files: files.length, insertions, deletions },
    files,
  });
}

// 2. 分支信息
const branchRaw = git(
  'for-each-ref',
  `--format=%(refname:short)${F}%(objectname)${F}%(refname)${F}%(HEAD)${F}%(upstream:short)${F}%(committerdate:iso-strict)`,
  'refs/heads',
  'refs/remotes'
).trim();

const branches = branchRaw
  .split('\n')
  .filter(Boolean)
  .map((line) => {
    const [name, sha, full, head, upstream, date] = line.split(F);
    const isRemote = full.startsWith('refs/remotes/');
    return {
      name,
      sha,
      remote: isRemote,
      head: head === '*',
      upstream: upstream || '',
      date: date || '',
    };
  })
  .filter((b) => !/^origin\/HEAD$/.test(b.name));

// 3. 仓库信息
const remoteUrl = (() => {
  try {
    return git('config', '--get', 'remote.origin.url').trim();
  } catch {
    return '';
  }
})();
const repoName = (() => {
  const m = remoteUrl.match(/[:/]([^/:]+\/[^/]+?)(?:\.git)?$/);
  return m ? m[1] : path.basename(REPO);
})();
const currentBranch = (() => {
  try {
    return git('rev-parse', '--abbrev-ref', 'HEAD').trim();
  } catch {
    return '';
  }
})();

const data = {
  repo: repoName,
  remoteUrl,
  path: REPO,
  head: (() => {
    try {
      return git('rev-parse', 'HEAD').trim();
    } catch {
      return '';
    }
  })(),
  currentBranch,
  generatedAt: new Date().toString(),
  generatedAtIso: new Date().toISOString(),
  branches,
  commits,
  ascii: git('log', '--all', '--graph', '--oneline', '--decorate', '--color=never'),
};

fs.writeFileSync(OUT, JSON.stringify(data, null, 2), 'utf8');
console.log(`OK -> ${OUT}`);
console.log(`commits=${commits.length} branches=${branches.length} repo=${repoName} head=${data.head.slice(0, 7)}`);
