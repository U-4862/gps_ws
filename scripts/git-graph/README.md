# git-graph — 单文件 Git 历史图前端

从 `~/obtst/.git-graph` 迁移过来的 Git 历史可视化页面，已改成**与仓库无关**：
默认分析本仓库（`scripts/git-graph/../..`），也支持指定任意仓库。

纯静态单文件，不需要服务端，浏览器直接打开 `git-graph.html` 即可。

## 用法

```bash
cd <仓库根目录>

node scripts/git-graph/gen-data.js     # 1. 读 git 历史 → data.json
node scripts/git-graph/inject.js       # 2. 把 data.json 内联进模板 → git-graph.html
xdg-open scripts/git-graph/git-graph.html
```

分析别的仓库：

```bash
node scripts/git-graph/gen-data.js /home/w/obtst
node scripts/git-graph/inject.js
# 注意：data.json / git-graph.html 固定生成在 scripts/git-graph/ 下，
# 换仓库分析会覆盖上一次的产物
```

## 文件

| 文件 | 说明 |
|---|---|
| `template.html` | 前端单页（HTML+CSS+JS 全内联），含 `__DATA_JSON__` 占位符，仓库无关 |
| `gen-data.js` | 生成 `data.json`：提交（拓扑序、父子、作者、时间、refs、逐文件增删行）、分支、`git log --graph` ASCII 图、仓库信息 |
| `inject.js` | 把 `data.json` 注入模板，输出 `git-graph.html`，标题随仓库名变化 |
| `data.json` | **生成产物**，约 1MB 量级（含逐文件 stat），可随时重建 |
| `git-graph.html` | **生成产物**，单文件页面，可随时重建 |

## 实现要点

- 数据来源：`git log --all --topo-order --decorate=full` + 每个 commit 的
  `git diff/show --name-status --numstat`（合并提交对比第一个父提交）
- 前端能力：提交图（泳道自动布局、合并边）、分支图例过滤、搜索、详情面板
  （文件变更/增删行）、ASCII 图、远程仓库超链接
- `gen-data.js` 支持环境变量 `GIT_GRAPH_REPO` 或第一个命令行参数指定仓库路径

## 注意

- `git log --all` 会把所有本地分支、远程跟踪分支以及 **stash ref** 都算进去，
  所以图里可能看到类似 `WIP on main: ...` 的 stash 提交。
- `data.json` 与 `git-graph.html` 已在 `.gitignore` 中忽略（只提交工具本身，产物随时重建）。
