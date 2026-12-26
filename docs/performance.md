# Measuring the robot loop's performance

The robot code runs a loop every 20 ms. A loop that takes longer delays the next one, so the robot reacts later and odometry samples queue up. These tools measure how long each part of the loop takes and how much memory it allocates, in simulation now and on SystemCore once we have one. Allocation matters because every allocated object has to be garbage collected, and collecting takes time from the robot code.

## What's logged every loop

| Entry | What it is |
| --- | --- |
| `LoggedRobot/FullCycleMS` | The whole loop, including AdvantageKit's work |
| `LoggedRobot/UserCodeMS` | The robot code's part of the loop |
| `LoggedRobot/GCCounts`, `LoggedRobot/GCTimeMS` | Garbage collections during the loop, and their time |
| `LoggedTracer/<part>MS` | Each part of the loop: `PhoenixRefresh`, each subsystem's `periodic` method, `Commands` (the rest of the command scheduler), and `RobotPeriodic` (the rest of `Robot.robotPeriodic`) |

A part is the stretch of the loop between two `LoggedTracer.endPart` calls. Each part's time, and with allocation tracing its memory, runs from the previous call (or the start of `Robot.robotPeriodic`) to its own `LoggedTracer.endPart("Name")`. The command scheduler runs the subsystems' `periodic` methods in the order the subsystems were created, so a subsystem whose `periodic` method doesn't end with a `LoggedTracer.endPart` call is counted in the next part. End every subsystem's `periodic` method with one, named for the subsystem.

`LoggedTracer` measures its times with `RobotController.getMonotonicTime`. AdvantageKit makes WPILib's other clocks, such as `Timer.getTimestamp`, report the time at which the loop started, for every call during the loop, so that a log can be replayed.

## Allocation tracing

Add `-PallocationTracing` to `./gradlew run` or `./gradlew deploy` to also log how much memory the loop allocates:

| Entry | What it is |
| --- | --- |
| `LoggedTracer/<part>AllocatedKB` | The memory that each part of the loop allocated |
| `LoggedTracer/FullLoopAllocatedKB` | The memory that the whole loop allocated, including AdvantageKit's work between loops |

It's off by default because it logs about a dozen more values every loop.

## The simulation benchmark

`./gradlew run -PsimBenchmark` runs the simulation without its GUI. Like every simulation, it starts the robot at the Start Point (5.27, 1.03, 180°), and it enables teleop, with nobody at the controls, so that it measures the code that runs while the robot is enabled, as the test plan below does on SystemCore. It waits 45 s, so that the JIT compiler has compiled the code that the loop runs, and then measures 3,000 loops (60 s), prints a report, and exits. It takes about 2 minutes.

- `-PsimBenchmark=N` measures N loops.
- `-PsimGc=NAME` uses a different garbage collector: one of GradleRIO's, `G1`, `G1_LongPause`, `G1_Base`, `ZGC`, `Serial`, `Parallel`, `Serial_PauseGoal`, or `Parallel_PauseGoal`. By default, the benchmark uses the collector that the robot is deployed with, ZGC.

The report looks like this:

```
===== Loop benchmark: 3000 iterations (60 s) after 2250 to warm up =====
JVM: OpenJDK 64-Bit Server VM 25.0.4.1, 10 processors
Robot: enabled in teleop
Iteration period: 20.00 ms mean, 41.0 ms max; 91 (3.0%) iterations started more than 1 ms late
Allocated: 324.1 KB per iteration (16.6 MB/s), including AdvantageKit's work
Process CPU: 20% of one core, 2% of all 10
Collector ZGC Minor Cycles: 0 collections, 0 ms
Collector ZGC Minor Pauses: 0 collections, 0 ms
Collector ZGC Major Cycles: 1 collections, 32 ms
Collector ZGC Major Pauses: 5 collections, 0 ms

Part of the loop          mean ms     max ms   KB/iteration
PhoenixRefresh              0.052       3.04            0.6
LEDs                        0.035       2.34            1.3
BFG                         0.024       3.20            2.4
EnergyMonitor               0.033       3.92            7.6
Drivetrain                  0.159      20.02           54.6
Vision                      0.220       6.06           59.0
Arm                         0.007       0.89            2.4
Elevator                    0.008       0.34            3.9
Manipulator                 0.016       1.74            2.8
Shooter                     0.010       4.24            5.6
Commands                    0.086       5.15            4.9
RobotPeriodic               0.021       3.47            7.8
(robotPeriodic total)       0.673                     152.9
```

Run it before and after a change to see the change's effect; #218 and #219 measured their savings with an earlier, temporary version of this. Keep in mind:

- A laptop is several times faster than SystemCore, so the times are lower than on the robot. With the same collector, the memory allocated is about the same, except in the simulated IO layers (below), and comparing two runs on the same computer is meaningful.
- The robot is enabled but doesn't move, since nobody is at the controls, so code that only runs while it moves (e.g., skid correction) isn't measured.
- It runs the simulated IO layers (CTRE's simulated devices and the simulated cameras), which don't do the same work as the real ones.
- Late starts depend on what else the computer is doing (in two runs of the same code, 7.5% and 18% of the iterations started late), and so do the parts' longest times. The memory allocated and the parts' mean times are steadier; compare those, in runs made one after the other.
- AdvantageKit's `LoggedRobot/FullCycleMS` in the simulation's log shows whether a late start was an overrun.

## JVM diagnostics on SystemCore

`./gradlew deploy -PjvmDiagnostics` deploys the robot code with:

- allocation tracing;
- garbage collection logs. The running program writes `/home/systemcore/jvm-gc.log`. When the robot program starts, the JVM renames the previous run's log to `jvm-gc.log.0`, `.1` or `.2`, reusing those names in turn, so the robot keeps the logs of the last four runs. Each log's first line is the time its run started.
- a flight recording for each run of the robot program, `/home/systemcore/jvm-recording-<start time>.jfr`. Java Flight Recorder, which is built into the JVM, records the run's garbage collections, how much CPU each thread uses, and samples of which code runs and which code allocates. It keeps the last 15 minutes, and writes them to the file when the program exits; until then, the running program's file is empty. A crash, a forced kill, or a loss of power loses that run's recording.

To collect them, restart the robot code from the Driver Station, so that the run you want writes its recording, and then run `./pull_jvm_diagnostics.sh`. It copies the logs and the finished recordings to a `jvm-diagnostics` folder, which git ignores, and deletes the copied recordings from the robot, so they don't pile up there. It tries the same addresses as deploy, and uses the first one that answers: `10.30.61.2` (from the team number), `172.27.0.1` (`172.26.0.1` on Windows), `172.30.0.1` and `robot.local`. Like deploy, it logs in as `systemcore`, whose password is `systemcore`. To use another address, pass it: `./pull_jvm_diagnostics.sh systemcore@ADDRESS`.

Open a flight recording in JDK Mission Control, or summarize it with `jfr summary <file>`; the garbage collection logs are text. Deploy again without `-PjvmDiagnostics` to turn the diagnostics off.

## Garbage collectors

GradleRIO runs the robot program on SystemCore with ZGC by default. `./gradlew deploy -PgcType=NAME` deploys with another of GradleRIO's collectors (listed above). The test plan below compares three:

| `-PgcType=` | JVM options | Trade-off |
| --- | --- | --- |
| `ZGC` (the default) | `-XX:+UseZGC` | Its pauses are well under a millisecond, but it does its work on other threads, which compete for SystemCore's 4 cores with the robot loop, Phoenix's odometry thread, NetworkTables, and logging. |
| `G1_LongPause` | `-XX:+UseG1GC -XX:MaxGCPauseMillis=5 -XX:GCTimeRatio=1` | It does most of its work while the robot code is paused, aiming for pauses under 5 ms. |
| `Serial` | `-XX:+UseSerialGC` | It collects on one thread, with the least overhead, and pauses the robot code for each collection. |

Which works best depends on SystemCore's CPU, so only the robot can tell; a laptop has more cores. ZGC also uses more memory for the same objects, because it can't compress object references: in the simulation benchmark, the robot code allocated about 13% less under G1 (133 KB per loop, against 153 KB under ZGC).

## Questions for log-analyzer

log-analyzer's `questions2027.json` asks, for each match, counting only the time that the robot is enabled (auto and teleop), as log-analyzer's measures do by default:

- the longest loop, and the 99th-percentile loop time;
- how many times, and for how many seconds, the loop overran 20 ms;
- how many garbage collections ran, and their total time;
- which part of the loop takes the longest (99th percentile);
- with allocation tracing on, how much memory the loop allocates, and which part allocates the most.

For comparison, the 2026 robot (on its roboRIO) at the October 2026 Roboteer Rumble had a 95th-percentile loop time of about 40 ms, a 99th percentile of about 50 ms, a longest loop of 74–111 ms, and about 640 overruns per match, while enabled.

Counting only enabled time also leaves out the JIT compiler's warm-up, because the robot code normally starts well before the robot is enabled. To measure the disabled time instead, add `--while disabled` to a question.

## The first SystemCore: a test plan

Run this the first time we have a SystemCore on a robot, and record the results in #202. It all runs on the bench, with the robot on blocks. Loop times, memory, and garbage collection depend on which code runs, and the robot code runs the same whether or not the wheels touch the carpet. The only exception is skid correction, which adds about 2 KB per loop while the wheels skid. The logs from carpet and field sessions add the loop times while really driving, through log-analyzer's questions, without extra time on the carpet. Overruns only matter while the robot is enabled, so each run measures the time that it's enabled.

Set up once:

- Put the robot on blocks, with an AprilTag in front of a camera, so that `Vision` processes pose observations as it does on the field.
- Keep the same Driver Station and dashboards open for every run; their NetworkTables traffic uses CPU too.

For each run, which takes about 8 minutes:

1. Deploy with the run's options (below).
2. Leave the robot disabled for a minute after the robot code starts, so that the JIT compiler has compiled the code that the loop runs; the robot's JIT alert shows for the first 45 s. log-analyzer's questions count only enabled time, so this warm-up isn't measured.
3. Enable teleop for 5 minutes, with nobody touching the controls, so that every run does the same work. Optionally, also run Swerve Rotation Tuning in utility mode, which turns the modules continuously.
4. Restart the robot code from the Driver Station, run `./pull_jvm_diagnostics.sh`, and save the AdvantageKit log.

The runs:

| Run | Deploy with | Measures |
| --- | --- | --- |
| 1 | `-PjvmDiagnostics` | The baseline, with ZGC |
| 2 | `-PjvmDiagnostics -PgcType=G1_LongPause` | G1, compared with run 1 |
| 3 | `-PjvmDiagnostics -PgcType=Serial` | Serial, compared with run 1 |
| 4 | no options | What the diagnostics themselves cost, compared with run 1 |
| 5 | `-PjvmDiagnostics`, with `ENABLE_EXTRA_LOGGING` set to `true` in `Constants.java` | What extra logging costs, compared with run 1 |

In the first run, also check how long the JIT compiler takes to warm up on SystemCore: plot `LoggedRobot/UserCodeMS` from when the robot code starts, and note when it settles. The 45 s alert and the one-minute wait were chosen for the roboRIO; if SystemCore takes longer, lengthen both. The alert is in `Robot.java`.

Optionally, also run `./gradlew run -PsimBenchmark` on a laptop with the same code. Like these runs, it measures the robot enabled in teleop with nobody at the controls. Comparing each part's time gives a rough factor for how much slower SystemCore is than the laptop, so that a later change's laptop numbers say something about the robot. The memory allocated should be about the same with the same collector, except in the IO layers, which are simulated on the laptop.

From each run, record, for the 5 minutes enabled:

- the loop's 99th-percentile and longest time, and its overruns (log-analyzer);
- the garbage collections' count and time (log-analyzer and the garbage collection log);
- the robot program's CPU use (the flight recording);
- the memory allocated per loop, and the parts that allocate the most (log-analyzer, with allocation tracing);
- each part's time, compared with the laptop's, if you ran the optional benchmark.

If G1 or Serial gives clearly lower 99th-percentile loop times and fewer overruns than ZGC, make it the default: set `deployArtifact.gcType` in `build.gradle`, and record why in #202.
