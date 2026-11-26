# Project Harbor

FREQUENCY Systems is software that modernizes and optimizes legacy operational data. Most operations already keep the records they need: draft sheets, receiving and location sheets, trailer load sheets, fuel tickets and service logs. What makes those records slow is the work around them. Someone reads a value and copies it onto a sheet, relays a count by radio, retypes it later, recounts stock when nobody is sure where it went, and works out totals by hand. FREQUENCY Systems removes those steps. It records each event where the work happens, calculates the result from it, checks related counts and totals against each other, and keeps a correction as a new revision beside the earlier record.

Project Harbor demonstrates that software. It's a harbor simulated in Unreal Engine 5.8 where four kinds of work run at the same time, and the software records all of them. Everything in it is a simulation. None of it is a field deployment, nothing here reads scanned paper or connects to an ERP system, and no time or cost savings have been measured.

| Area | Legacy record | Data captured | Check or calculation | Resulting record | Manual step removed |
| --- | --- | --- | --- | --- | --- |
| Six-phase survey | Draft sheets, ballast notes and cargo tallies relayed by radio | Six hull-station drafts on the empty and loaded barge, the water reference, the configured water density and the recorded ballast | Displacement from the hull geometry, minus the ballast change, reconciled against the crane transfers confirmed in the same run | A survey record with every phase, station and transfer, and the calculated cargo beside the confirmed cargo | Reading draft marks onto a sheet, relaying load counts and doing the tonnage arithmetic by hand |
| Supply hub | Receiving and location sheets, recounts and delivery logs | Each pallet move by one of eight forklifts, counted when the forks release it on its stand, with the forklift's cargo, counts and status | Pallets on hand kept apart from cumulative deliveries; the eight forklift records must add up to the hub's totals | One record per forklift plus the hub's totals | Recounting stock, re-entering locations and radio calls asking where a pallet went |
| Loading bays | Door tallies, trailer load sheets and hand weight calculations | Each pallet's simulated weight when the forks clear it, with its trailer | Running total and average per trailer, rejected if they don't match the pallet weights; loading confirmed separately once the forklift clears the trailer | One record per trailer with every pallet weight, the total and the average | Tallying at the door and working out weights by hand |
| Service trucks | Fuel tickets, service logs and radio dispatch requests | Completed work that makes a machine due, the dispatch assignment and the job's progress | Dispatch rules pick the truck; the record follows the job's state through the stop | One record per truck naming the truck, the target machine and the job's state, with its history | A radio dispatch call and a ticket written up after the job |

## Watch it

- [Full demonstration, 12:20](https://www.youtube.com/watch?v=VZKQvV5SltA): opening at 0:00, six-phase survey at 0:40, supply hub at 4:58, loading bays at 6:51, service trucks at 8:54, saved result at 11:02
- [Six-phase barge draft survey (Project Harbor 1/4)](https://youtube.com/shorts/2c7AHK9Lo6E)
- [Supply hub inventory tracking (Project Harbor 2/4)](https://youtube.com/shorts/T5NinAUc5aA)
- [Outbound loading bays and weights (Project Harbor 3/4)](https://youtube.com/shorts/q2sVWJfwAxU)
- [Fleet fuel and service records (Project Harbor 4/4)](https://youtube.com/shorts/MlsLjnoujXQ)
- [Channel](https://www.youtube.com/@dre-frequency) and [project page](https://www.freqsystems.dev/harbor)

The full demonstration and clips 1, 2 and 4 come from one recorded run, `survey-20261115T212747-3BEE8463`. Clip 3 comes from a second run, `survey-20261119T063305-10D09934`, recorded after pallet weights were added. The figures below keep the two runs apart.

## How the software works

The same path carries all four areas, from the moment something happens in the harbor to the record in the database.

1. A C++ component in Unreal observes an event: a survey phase, a draft reading, a crane transfer, a forklift's handoff or a service job.
2. `FreqDraftSurveyOutbox` writes the event to disk before sending it, so a crash or a stopped service doesn't lose it.
3. `FreqDraftSurveyClient` sends it as HTTP/JSON to the TypeScript and Node.js service on the same machine, one record at a time. The send counts as delivered only after the service's receipt confirms it stored the record. A rejected record holds the queue until it's resolved, so nothing is skipped.
4. The service rejects input it can't trust: unknown fields, missing or wrong units, impossible timestamps, conflicting repeats, totals that don't match their parts, and simulated data that isn't labeled as simulated. A resent event that matches the stored one comes back as a duplicate instead of becoming a second entry.
5. The service saves the record in SQLite. A corrected report becomes a new revision, and the earlier report stays.
6. It calculates same-run totals and reconciles them, so the survey, the hub, the bays and the trucks all read from the same records. Read-only pages (`/lidar` and `/harbor`) show the latest readings and label stale or disconnected data as such.

`software/API.md` documents every route.

## The four areas

### 1. Six-phase barge draft survey

**Legacy record.** A draft survey works out how much cargo went onto a barge from how much deeper the hull sits. Done the old way, someone reads the draft marks by eye, writes them on a draft sheet, notes the ballast separately, and a stevedore relays load counts by radio or hand signal between the crane, the barge and whoever keeps the record. The tonnage is then worked out by hand.

**What changed.** A drone reads the empty receiving barge at six hull stations: bow, middle and stern on both sides. The survey then moves through ballast adjustment and crane position. During cargo load, the crane makes twelve transfers, and each one counts only after its cargo settles in the receiving hold. After trim correction, the drone reads the same six stations on the loaded hull. Every reading and transfer goes into the record with its time and source.

**How it's calculated.** The software turns the drafts into displacement using the hull's geometry and a water density, subtracts any ballast change and other non-cargo weight, and compares the cargo change with the transfers the crane confirmed in the same run. Water and ballast matter because the same draft means more tonnes in denser water, waves move the reading, and pumped ballast sinks the hull without adding cargo. So the calculation uses the mean water level, a configured freshwater density of 1,000 kg/m³ (a set value, not a sensor reading) and the recorded ballast, and wave height is stored apart from draft.

**Resulting record.** One survey record holds every phase, station reading and transfer step, the calculated cargo and the confirmed cargo side by side. In the recorded run, the survey calculated 224.439 t from the drafts against 224.438 t of confirmed cargo, over 12 of 12 transfers. Mean draft went from 0.762 m to 1.012 m, displacement from 689.16 t to 913.60 t, and the ballast change was 0 t.

**Why it's more efficient.** Nobody copies draft readings onto a sheet, relays a load count or does the tonnage arithmetic. The cargo figure is calculated from the recorded readings and checked against the recorded transfers, so a disagreement shows up in the record instead of in a later recount.

- Unreal: `FreqVesselSurveyComponent` runs the six phases and reads the stations. `FreqVesselHydrostatics` computes displacement from the hull mesh. `FreqVesselBallastModel` handles the ballast tanks, and `FreqVesselWaterQuery` handles the water reference. `FreqHarborScriptedTransferComponent` and `FreqSC1LoadLogic` run the crane's transfers and decide when a load is full and confirmed.
- Software: `survey-runs.ts` stores the phases, stations and transfer steps. `survey-totals.ts` calculates the same-run totals, and `domain.ts` holds the survey calculation and input checks.

### 2. Supply hub

**Legacy record.** Incoming material becomes inventory on receiving and location sheets and in delivery logs. Keeping them right takes counting rounds, re-entering locations and radio calls asking where a pallet went.

**What changed.** Pallets arrive on receiving rows outside four gates. Eight forklifts, two per gate, carry them to 24 stands inside the hub. A pallet counts as stored only after the forks release it and it rests on its stand. Pallets aren't counted while they're being carried.

**How it's checked.** The hub keeps two numbers apart: pallets resting on the stands now, and deliveries confirmed so far. Each forklift has its own record with its ID and gate (for example W2, through the west gate), its cargo, progress, both counts and current status, and the eight records must add up to the hub's totals.

**Resulting record.** One record per forklift and the hub's totals. At one moment in the recorded run, both the records and the drone's card read 50 deliveries and 7 pallets resting.

**Why it's more efficient.** Stock on hand and each pallet's handling come from the record as the work happens, so nobody recounts the hub or radios to find a pallet, and a mismatch between a forklift and the hub total is visible right away.

- Unreal: `FreqForkliftHandoff` composes each forklift's record (`ComposeHubRecord`) from its identity, cargo, both counts and current status. `FrequencyHarborSiteFleetAssignments.cpp` assigns the hub work. `FreqHarborSectionDroneComponent` and `FreqHarborScanner` drive the drone and its on-screen card.
- Software: `survey-run-contract.ts` defines the supporting-vehicle records, and `lidar-page.ts` shows them beside the survey.

### 3. Loading bays and weights

**Legacy record.** Loading an outbound trailer usually means a tally at the door, a trailer load sheet and pallet weights worked out by hand.

**What changed.** The scenario is an outbound trailer that leaves sealed with eight to twelve pallets. The recording shows the first three pallets going into each of four trailers, starting at the far end inside the trailer and working back toward the doors. The forklift reads each pallet's simulated weight when the forks clear it, and that weight is recorded against its trailer.

**How it's calculated and checked.** The software keeps each trailer's pallet weights in order with a running total and average, and it rejects a stated total or average that doesn't match the weights. The weight event and the loaded count are separate. A pallet that has just been set down reads as placed while the forklift is still clearing, and it counts as loaded once the forklift is clear of the trailer. Each trailer's count goes from 0 of 3 to 3 of 3 for those first three pallets, and then the demonstration closes its doors. Three pallets is what this recording loads, not a full trailer.

**Resulting record.** One record per trailer with every pallet weight, the total and the average. In the second run, trailer two carried survey cases at 138 kg per pallet. Its three pallets weighed 138, 138 and 138 kg, and after the third the card locked in 3 pallets, 414 kg and an average of 138 kg. The software held the same per-trailer figures for all four trailers. These are simulated masses, not scale weights.

**Why it's more efficient.** The operator has the weight, the running total and the average before backing down the ramp. Nobody tallies at the door or works the weights out by hand, and a total that doesn't match its pallets can't be stored.

Some parts of the loading workflow are development goals the recording doesn't demonstrate:
- matching pallets to products or work orders
- gate check-in, seal checks and departure
- using the average of the first two confirmed loads as a reference and checking later loads against it, with a target of 99% accuracy

- Unreal: `FreqForkliftHandoff` handles the trailer positions, the placed-then-confirmed handoff and the weights. `FreqHarborScanner` writes the bay's weight line on the card.
- Software: `survey-runs.ts` and `lidar-page.ts` store and show each trailer's pallets, total and average.

### 4. Service trucks

**Legacy record.** Fueling and maintenance usually run on fuel tickets, service logs, radio dispatch requests and a ticket somebody writes up after the job.

**What changed.** Completed work makes a machine due for service, and dispatch rules assign a truck. Two fuel trucks cover the diesel vehicles. Forklift maintenance is separate: a maintenance truck services the forklifts at a service pad, and a due forklift finishes its current trip before driving over. A forklift's delivery counts stay where they were through its service stop.

**How it's recorded.** The record follows the job as it happens. It names the truck, the target machine and the job's state, including "hose connected" while fuel flows. The hose is stowed before the truck moves on, and the history stays in the record after the stop.

**Resulting record.** One record per truck with its current job, its target and any reason it's waiting, plus the job history.

**Why it's more efficient.** The work itself calls the truck, so nobody radios for one, and the job is in the record while it happens instead of on a ticket written up later. The dispatch rules run inside the simulation. The software records them and sends no commands to machinery.

- Unreal: `FrequencyHarborSiteFleetAssignments.cpp` decides when a machine is due and assigns trucks. It also handles the fuel lines. `FreqServiceTruckRoute` plans the trucks' routes. The service tests are `FreqServiceDutyTests.cpp` and `FreqServiceRunTests.cpp`.
- Software: the same supporting-vehicle records as the hub, with each vehicle's job, target and any reason it's waiting.

## What it doesn't do

- The weights and tonnages are simulated values, not certified survey or scale figures.
- It doesn't read scanned paper records or connect to an ERP system.
- It doesn't control a real crane, forklift or truck.
- It doesn't recognize products, SKUs or work orders.
- It doesn't handle gate check-in, seal checks or departures.
- It claims no measured savings in time, labor, fuel or cost.
- It doesn't yet have the first-two-load reference, and it hasn't reached the 99% accuracy target against an independent reference. That work is still in development.

## Run the software

You need Node.js 22.23 or later.

```bash
cd software
npm ci
npm test
```

`npm test` compiles the TypeScript and runs 60 tests in six suites: application, survey runs, survey totals, survey query performance, harbor and the LiDAR page. Several tests start the real server on a free port with a temporary database.

To run the service yourself, give it its own port and database:

```bash
FREQ_PORT=19630 FREQ_DB_PATH=./var/portfolio.sqlite npm start
```

It then listens on `http://127.0.0.1:19630`, and `http://127.0.0.1:19630/health` should answer with `"status":"ok"`. Without those two settings, the service uses its source defaults: port 9630 and `var/frequency.sqlite`. A machine that already runs the working FREQUENCY service may have port 9630 in use, so keep this copy on its own port and database. The service only accepts requests from the same machine.

## What's in this repository

- `software/` is the survey service, in TypeScript on Node.js with SQLite. Compiled, it matches the November 19, 2026 release that recorded the loading-weights run byte for byte, except one comment where a name was replaced.
- `unreal/` holds 43 C++ files from the Unreal project, covering the four areas above and the connection to the software. The Unreal automation tests sit beside the code they test. These files are excerpts. They depend on the rest of the project, including the barge and crane actors, the water system and the 3D assets, which stay private. They won't build on their own.

## My role

I set the requirements and the acceptance checks for each change. I decided how the harbor and the software should behave, and the code comments marked "project owner" record some of those decisions with their dates. I judged every result against the running simulation, the event logs and the stored records, and I sent work back when it didn't hold up.

## Changes from the working project

- The service in the working project also serves a later tank-farm simulation. Its routes were removed from `server.ts` here.
- In code comments, my name now reads "project owner". One crane state was renamed to `AwaitingOwnerReview` for the same reason.
- A hard-coded local folder for debugging pictures now points to the project's `Saved` folder.
- One test label changed, and `npm test` now runs all six suites instead of one.

## History

The Unreal project began on July 6, 2026, and the survey software in early September 2026. The run behind the full demonstration was recorded on November 15, the loading-weights run on November 19, and the full demonstration went public on November 23. I put this repository together on November 26, 2026 from the project's working folders, so its commit history starts on that date.

Copyright FREQ Systems. All rights reserved. The code is published so it can be read and run. It isn't licensed for reuse.
