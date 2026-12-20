# 开发计划与状态机

> 本文件是所有 Milestone 的顶层索引与状态总览。每个 Milestone 的详细任务书与评审记录在
> `docs/milestones/milestone-NNN/` 下（`spec.md` + `review-log.md`），编号统一用 3 位数字、
> 全局唯一且永不回收/重命名（即使某个 Milestone 中途废弃，编号也作废不复用）。
>
> 战术级别的局部改动（如优化某个热点函数、修复一个孤立缺陷）不需要新建独立条目：若有战略级影响（改变了
> 某个 Milestone 的范围/验收标准），直接更新对应 Milestone 的 `spec.md`；
> 若无战略级影响，在对应 Milestone 的开发过程中处理即可，不必强制记录。
>
> 本地开发约定：详细计划、任务书和评审记录留在本地，不作为公开仓库的交付物。
>
> 本文件已于 2026-12-20 套用 [.agents/prompts/reset-development-history.md](../.agents/prompts/reset-development-history.md)
> 经人工确认（"确认清空全部历史"）清空全部历史 Milestone 记录；`docs/milestones/` 此前未被
> Git 跟踪，被清空的记录不在 Git 历史中，已无法追溯。下一轮开发的 Milestone 编号从 001 重新开始。

## 状态定义

| 状态 | 含义 |
|---|---|
| 未开始 | 尚未有 Dev Agent 进场 |
| 开发中 | Dev Agent 正在实现（套用 `.agents/prompts/milestone-implement.md`） |
| 评审中 | 等待 Review Agent 给出本轮意见（套用 `.agents/prompts/milestone-code-review.md`） |
| 待修改 | Review Agent 已给出意见，等待 Dev Agent 处理（套用 `.agents/prompts/apply-review-feedback.md`） |
| 已收敛 | 最新一轮 review-log.md 中 🚨=0 且 ⚠️=0，尚未正式关闭 |
| 已完成 | 已套用 `.agents/prompts/milestone-close.md` 正式关闭 |
| 已归档 | 已套用 `.agents/prompts/milestone-archive.md`，详细记录收纳进 `docs/milestones/phases/` 下的阶段小结 |
| 已撤销 | 经人工确认取消未启动计划，保留编号和原任务书 |
| 已终止 | 经人工确认停止已开展的路线，保留未通过的验收和评审结论 |

## 当前 Milestone（默认编号指针）

**当前默认编号：尚未开始新一轮开发，下一个可用编号为 001**

默认按此编号加载任务书。用户明确指定其他编号时，以用户指定为准。

2026-12-20 已核对 [NMPC 数学原理](NMPC.md)与七维求解路径，四例 Release 回放及待修正的实现差异见[已知限制](known-limitations.md)。本次仅修订文档，未启动实现任务。

## Milestone 列表

| 编号 | 交付范围 | 前置项 | 状态 | 开发与评审 |
|---|---|---|---|---|

## 规模化：可选的阶段归档（大多数项目不需要）

如果本项目生命周期长、Milestone 数量会积累到几十上百个（比如多年持续维护的大型 repo），当这张表读起来开始吃力时（通常是一个自然的阶段边界，如"主力开发转维护"），可以人工触发 [.agents/prompts/milestone-archive.md](../.agents/prompts/milestone-archive.md)：Agent 起草阶段小结（`docs/milestones/phases/phase-N-xxx.md`），人工校对定稿后，把已归档区间在本表收起为一行，未归档的 Milestone 继续按行展示。

**这是可选能力，不是必须遵循的结构**——如果项目规模有限（如一个几十个 Milestone 就基本稳定的工具库），永远用上面的扁平列表即可，不需要引入 `phases/` 目录。归档过程**不会**移动或删除任何 `docs/milestones/milestone-NNN/` 原始目录，只新增摘要文件，避免破坏历史链接。
