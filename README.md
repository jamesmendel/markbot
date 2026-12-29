# Mark Bot

A self-propelled GPS race mark for Melges 15 club racing at Mission Bay Yacht Club (MBYC), San Diego. It drives to a position and holds station there, replacing an anchored buoy. We are building one prototype to prove station-keeping before committing to a fleet.

**Status (Dec 21, 2026):** design complete, parts arriving, settings drafted and software tools in place; all simulated tests pass; nothing run on hardware yet. Stock check Dec 22; build starts Dec 23.

## Docs

| Doc | Read it for |
|---|---|
| [Overview](docs/overview.md) | Purpose, what success looks like, physical design, budget, decisions |
| [Architecture](docs/architecture.md) | How the parts fit together, power, control and safety behavior |
| [Wiring](docs/wiring.md) | Power and signal connections, pin to pin |
| [Configuration](docs/configuration.md) | ArduPilot settings, checked against the current release |
| [Software](docs/software.md) | Commands, simulator, first bench session |
| [Telemetry radio settings](docs/software.md#telemetry-radio-settings) | Read, change, save and load RFD900x settings |
| [Bill of materials](docs/bill-of-materials.md) | Parts, sources, receiving status |
| [Build and test](docs/build-and-test.md) | Assembly order, bench checks, water tests, operating rules |
| [Backlog](docs/backlog.md) | Ideas for later: race controller app, several bots |
| [Open items](docs/open-items.md) | What needs a decision, an action or a check; risks; roadmap |

`handoff/` is the original planning package, kept unchanged as a record. Where it disagrees with `docs/`, `docs/` is current.
