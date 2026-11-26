# Project Harbor

FREQUENCY Systems modernizes and optimizes legacy operational data. It takes observations from the work itself, checks them, calculates the results, preserves corrections and prepares the records for review. A crane moving cargo, a forklift storing a pallet or a truck refueling a machine often turns into a reading copied onto a sheet, a tally retyped later or a radio call to whoever keeps the record. The software removes those routine steps, and it keeps each result with its source and history.

Project Harbor is the first demonstration. It's a harbor simulated in Unreal Engine 5.8 where four kinds of work run at the same time, and the software records all of them. Everything in it is a simulation. None of it is a field deployment.

| Area | Legacy record | Manual step removed | What the demonstration provides |
| --- | --- | --- | --- |
| Six-phase survey | Draft-survey sheets, ballast notes and load tallies | Draft readings copied onto a sheet by hand, and load counts relayed by radio or hand signal | Station and phase observations with their source and time. Cargo is calculated from the drafts and reconciled against the confirmed crane transfers. The calculation uses the mean water level, a configured freshwater density of 1,000 kg/m³ and the recorded ballast. Wave height is stored separately and isn't counted as cargo. |
| Supply hub | Receiving and location sheets, inventory counts and delivery logs | Recounting, re-entering locations and radio calls asking where a pallet went | Pallet moves by the eight hub forklifts, two per gate, counted once the forks clear. On-hand and cumulative counts are kept apart, and each forklift's record reconciles with the hub's totals. |
| Loading bays | Trailer load sheets and pallet-weight calculations | Tallying at the door and working out weights by hand | Each confirmed handoff of the first three pallets into a trailer, with the pallet's simulated weight, the running total and the average. |
| Service trucks | Fuel tickets, equipment-service logs and dispatch requests | A radio dispatch call and a ticket written up later | Simulated work makes a job due. The record names the truck, the machine and the job's state, and it keeps the history. The software records the simulation and doesn't control real machinery. |

## Watch it

- [Full demonstration, 12:20](https://www.youtube.com/watch?v=VZKQvV5SltA): opening at 0:00, six-phase survey at 0:40, supply hub at 4:58, loading bays at 6:51, service trucks at 8:54, saved result at 11:02
- [Six-phase barge draft survey (Project Harbor 1/4)](https://youtube.com/shorts/2c7AHK9Lo6E)
- [Supply hub inventory tracking (Project Harbor 2/4)](https://youtube.com/shorts/T5NinAUc5aA)
- [Outbound loading bays and weights (Project Harbor 3/4)](https://youtube.com/shorts/q2sVWJfwAxU)
- [Fleet fuel and service records (Project Harbor 4/4)](https://youtube.com/shorts/MlsLjnoujXQ)
- [Channel](https://www.youtube.com/@dre-frequency) and [project page](https://www.freqsystems.dev/harbor)

The full demonstration and clips 1, 2 and 4 come from one recorded run, `survey-20261115T212747-3BEE8463`. Clip 3 comes from a second run, `survey-20261119T063305-10D09934`, recorded after pallet weights were added. The figures below keep the two runs apart.

## The four areas

### 1. Six-phase barge draft survey

A drone reads the empty receiving barge at six hull stations: bow, middle and stern on both sides. The survey then moves through ballast adjustment and crane position. During cargo load, the crane makes twelve transfers, and each one counts only after its cargo settles in the receiving hold. After trim correction, the drone reads the same six stations on the loaded hull.

The software turns those drafts into displacement using the hull's geometry and a water density. It subtracts any ballast change and other non-cargo weight, then compares the result with the transfers the crane confirmed. In the recorded run, the survey calculated 224.439 t from the drafts against 224.438 t of confirmed cargo. Mean draft went from 0.762 m to 1.012 m, displacement from 689.16 t to 913.60 t, and the ballast change was 0 t. The water density is a configured freshwater value of 1,000 kg/m³, not a sensor reading. Wave height is stored apart from draft.

- Unreal: `FreqVesselSurveyComponent` runs the six phases and reads the stations. `FreqVesselHydrostatics` computes displacement from the hull mesh. `FreqVesselBallastModel` handles the ballast tanks, and `FreqVesselWaterQuery` handles the water reference. `FreqHarborScriptedTransferComponent` and `FreqSC1LoadLogic` run the crane's transfers and decide when a load is full and confirmed.
- Software: `survey-runs.ts` stores the phases, stations and transfer steps. `survey-totals.ts` calculates the same-run totals, and `domain.ts` holds the survey calculation and input checks.

### 2. Supply hub

Pallets arrive on receiving rows outside four gates. Eight forklifts, two per gate, carry them to 24 stands inside the hub. A pallet counts as stored only after the forks release it and it rests on its stand. Pallets aren't counted while they're being carried. The hub keeps two numbers apart: pallets resting on the stands now, and deliveries confirmed so far. Each forklift has its own record, and the eight records add up to the hub's totals. At one moment in the recorded run, both the records and the drone's card read 50 deliveries and 7 pallets resting.

- Unreal: `FreqForkliftHandoff` composes each forklift's record (`ComposeHubRecord`) from its identity, cargo, both counts and current status. `FrequencyHarborSiteFleetAssignments.cpp` assigns the hub work. `FreqHarborSectionDroneComponent` and `FreqHarborScanner` drive the drone and its on-screen card.
- Software: `survey-run-contract.ts` defines the supporting-vehicle records, and `lidar-page.ts` shows them beside the survey.

### 3. Loading bays and weights

The scenario is an outbound trailer that leaves sealed with eight to twelve pallets. The recording shows the first three pallets going into each of four trailers, starting at the far end inside the trailer and working back toward the doors. A pallet that has just been set down reads as placed, with the forklift still clearing. It counts once the forklift is clear. Each trailer's count goes from 0 of 3 to 3 of 3 for those first three pallets, and then the demonstration closes its doors. Three pallets is what this recording loads, not a full trailer.

In the second run, the forklift reads each pallet's simulated weight when the forks clear it. Trailer two carried survey cases at 138 kg per pallet. After the third pallet, the card locked in 3 pallets, 414 kg and an average of 138 kg, and the software held the same figures for all four trailers. These are simulated masses, not scale weights.

Some parts of the loading workflow are development goals the recording doesn't demonstrate:
- matching pallets to products or work orders
- gate check-in, seal checks and departure
- using the average of the first two confirmed loads as a reference and checking later loads against it, with a target of 99% accuracy

- Unreal: `FreqForkliftHandoff` handles the trailer positions, the placed-then-confirmed handoff and the weights. `FreqHarborScanner` writes the bay's weight line on the card.
- Software: `survey-runs.ts` and `lidar-page.ts` store and show each trailer's pallets, total and average.

### 4. Service trucks

Completed work makes a machine due for service. Two fuel trucks cover the diesel vehicles, and a maintenance truck services the forklifts at a service pad. A due forklift finishes its current trip before driving over. The record shows which truck, which machine and the job's state, including "hose connected" while fuel flows. The hose is stowed before the truck moves on. A forklift's delivery counts stay where they were through its service stop.

The dispatch rules run inside the simulation. The software records them, and it sends no commands to machinery.

- Unreal: `FrequencyHarborSiteFleetAssignments.cpp` decides when a machine is due and assigns trucks. It also handles the fuel lines. `FreqServiceTruckRoute` plans the trucks' routes. The service tests are `FreqServiceDutyTests.cpp` and `FreqServiceRunTests.cpp`.
- Software: the same supporting-vehicle records as the hub, with each vehicle's job, target and any reason it's waiting.

## How a record gets from the harbor to the software

1. A component in Unreal observes something: a survey phase, a transfer step or a forklift's handoff.
2. `FreqDraftSurveyOutbox` writes the observation to disk before sending it, so a crash or a stopped service doesn't lose it.
3. `FreqDraftSurveyClient` sends it over HTTP to the service on the same machine, one record at a time. The send counts as delivered only after the service confirms it stored the record. A rejected record holds the queue until it's resolved.
4. The service rejects input it can't trust: unknown fields, missing units, impossible timestamps, conflicting repeats, or simulated data that isn't labeled as simulated.
5. It saves the record in SQLite. Corrections create new revisions, and earlier reports stay.
6. It calculates same-run totals and serves read-only pages (`/lidar` and `/harbor`) that show the latest readings and label stale or disconnected data as such.

`software/API.md` documents every route.

## What it doesn't do

- The weights and tonnages are simulated values, not certified survey or scale figures.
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
