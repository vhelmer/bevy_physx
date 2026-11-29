# Project documentation

| Document | Purpose |
|---|---|
| [analysis.md](analysis.md) | Audit of the inherited 0.9.0 code: what to keep and what is broken (historical snapshot) |
| [research.md](research.md) | Ecosystem versions, PhysX and binding landscape, Bevy and FFI practices (dated) |
| [architecture.md](architecture.md) | Target architecture: layers, ECS model, lifecycle, schedule, GPU |
| [migration-0.9.md](migration-0.9.md) | Port an application from bevy_mod_physx 0.9 |
| [api-compatibility.md](api-compatibility.md) | Rust API policy and semver checks |
| [roadmap.md](roadmap.md) | Phases, exit criteria and open decisions |
| [gap-analysis.md](gap-analysis.md) | Gaps against the O3DE PhysX gem and the PhysX SDK (dated), planned as Phase 6 |
| [licensing.md](licensing.md) | Upstream attribution and third-party license obligations |
| [adr/](adr/) | Architecture decision records: one decision per file, never rewritten (supersede with a new ADR instead) |

To add an ADR, copy the format of an existing one and number it sequentially. Include
`Status`, `Date`, `Context`, `Decision` and `Consequences`.
