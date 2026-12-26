package first.lib.util;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;

/**
 * Measures how long each part of the robot loop takes and how much memory it allocates, over a set
 * number of iterations, and prints a report. In simulation, the robot program then exits, so a
 * benchmark runs unattended (e.g., ./gradlew run -PsimBenchmark); refer to docs/performance.md.
 *
 * <p>The benchmark is enabled by the benchmarkLoops system property, the number of iterations to
 * measure. A system property is a name=value setting passed to the JVM when the robot program
 * starts; ./gradlew run -PsimBenchmark=N passes -DbenchmarkLoops=N. The benchmark starts measuring
 * after benchmarkWarmupLoops iterations (2,250, or 45 seconds, by default), once the JIT compiler
 * has compiled the code that the loop runs. The parts of the loop are the ones that LoggedTracer
 * measures.
 *
 * <p>In simulation, the robot starts at the Start Point, and Robot.simulationInit enables teleop
 * when a benchmark is requested, so that the benchmark measures the code that runs while the robot
 * is enabled.
 */
public final class LoopBenchmark {
  private LoopBenchmark() {}

  private static final int LOOPS = Integer.getInteger("benchmarkLoops", 0);
  private static final int WARMUP_LOOPS = Integer.getInteger("benchmarkWarmupLoops", 2250);

  // an iteration that starts this long after the previous one started late: either the previous
  // iteration overran, or the operating system ran something else (AdvantageKit's
  // LoggedRobot/FullCycleMS tells which)
  private static final double LATE_PERIOD_MS = 21.0;

  /** The totals for one part of the loop. */
  private static class Part {
    private double totalMS;
    private double maxMS;
    private long totalBytes;
  }

  private static final Map<String, Part> parts = new LinkedHashMap<>();

  private static int completedLoops = 0;
  private static int measuredLoops = 0;
  private static boolean measuring = false;
  private static double totalPeriodMS = 0.0;
  private static double maxPeriodMS = 0.0;
  private static int lateStarts = 0;
  private static long totalLoopBytes = 0;

  // the collectors' counts and times, the process's CPU time, and the time when measuring started
  private static long[] startCollections;
  private static long[] startCollectionMS;
  private static long startCpuNanos;
  private static long startNanos;

  /**
   * Returns true if a benchmark has been requested.
   *
   * @return true if the benchmarkLoops system property is positive
   */
  public static boolean isEnabled() {
    return LOOPS > 0;
  }

  /**
   * Adds one part of an iteration.
   *
   * @param name the part's name, as given to LoggedTracer.endPart
   * @param elapsedMS how long the part took, in milliseconds
   * @param allocatedBytes how much memory the part allocated, in bytes
   */
  static void addPart(String name, double elapsedMS, long allocatedBytes) {
    if (!measuring) {
      return;
    }
    Part part = parts.computeIfAbsent(name, n -> new Part());
    part.totalMS += elapsedMS;
    part.maxMS = Math.max(part.maxMS, elapsedMS);
    part.totalBytes += allocatedBytes;
  }

  /**
   * Ends an iteration, starting or ending the measurement when it's time to.
   *
   * @param periodMS the time from the start of the iteration to the start of the next, in
   *     milliseconds
   * @param allocatedBytes the memory that the entire iteration allocated, in bytes
   */
  static void endLoop(double periodMS, long allocatedBytes) {
    if (!isEnabled()) {
      return;
    }
    completedLoops++;
    if (!measuring) {
      if (completedLoops >= WARMUP_LOOPS) {
        start();
      }
      return;
    }

    measuredLoops++;
    totalPeriodMS += periodMS;
    maxPeriodMS = Math.max(maxPeriodMS, periodMS);
    if (periodMS > LATE_PERIOD_MS) {
      lateStarts++;
    }
    totalLoopBytes += allocatedBytes;

    if (measuredLoops == LOOPS) {
      measuring = false;
      System.out.println(report());
      if (RobotBase.isSimulation()) {
        System.exit(0);
      }
    }
  }

  private static void start() {
    List<GarbageCollectorMXBean> collectors = ManagementFactory.getGarbageCollectorMXBeans();
    startCollections = new long[collectors.size()];
    startCollectionMS = new long[collectors.size()];
    for (int i = 0; i < collectors.size(); i++) {
      startCollections[i] = collectors.get(i).getCollectionCount();
      startCollectionMS[i] = collectors.get(i).getCollectionTime();
    }
    startCpuNanos = processCpuNanos();
    startNanos = System.nanoTime();
    measuring = true;
  }

  private static String report() {
    double seconds = (System.nanoTime() - startNanos) / 1e9;
    StringBuilder text = new StringBuilder();
    text.append(
        String.format(
            "%n===== Loop benchmark: %d iterations (%.0f s) after %d to warm up =====%n",
            measuredLoops, seconds, WARMUP_LOOPS));
    text.append(
        String.format(
            "JVM: %s %s, %d processors%n",
            System.getProperty("java.vm.name"),
            System.getProperty("java.version"),
            Runtime.getRuntime().availableProcessors()));
    String robotState =
        RobotState.isTeleopEnabled()
            ? "enabled in teleop"
            : (RobotState.isEnabled() ? "enabled" : "disabled");
    text.append(String.format("Robot: %s%n", robotState));

    text.append(
        String.format(
            "Iteration period: %.2f ms mean, %.1f ms max; %d (%.1f%%) iterations started more than"
                + " 1 ms late%n",
            totalPeriodMS / measuredLoops,
            maxPeriodMS,
            lateStarts,
            100.0 * lateStarts / measuredLoops));
    text.append(
        String.format(
            "Allocated: %.1f KB per iteration (%.1f MB/s), including AdvantageKit's work%n",
            totalLoopBytes / 1024.0 / measuredLoops, totalLoopBytes / 1e6 / seconds));

    long cpuNanos = processCpuNanos() - startCpuNanos;
    if (cpuNanos > 0) {
      text.append(
          String.format(
              "Process CPU: %.0f%% of one core, %.0f%% of all %d%n",
              100.0 * cpuNanos / 1e9 / seconds,
              100.0 * cpuNanos / 1e9 / seconds / Runtime.getRuntime().availableProcessors(),
              Runtime.getRuntime().availableProcessors()));
    }

    List<GarbageCollectorMXBean> collectors = ManagementFactory.getGarbageCollectorMXBeans();
    for (int i = 0; i < collectors.size(); i++) {
      text.append(
          String.format(
              "Collector %s: %d collections, %d ms%n",
              collectors.get(i).getName(),
              collectors.get(i).getCollectionCount() - startCollections[i],
              collectors.get(i).getCollectionTime() - startCollectionMS[i]));
    }

    text.append(
        String.format(
            "%n%-22s %10s %10s %14s%n", "Part of the loop", "mean ms", "max ms", "KB/iteration"));
    double totalMS = 0.0;
    long totalBytes = 0;
    for (Map.Entry<String, Part> entry : parts.entrySet()) {
      Part part = entry.getValue();
      totalMS += part.totalMS;
      totalBytes += part.totalBytes;
      text.append(
          String.format(
              "%-22s %10.3f %10.2f %14.1f%n",
              entry.getKey(),
              part.totalMS / measuredLoops,
              part.maxMS,
              part.totalBytes / 1024.0 / measuredLoops));
    }
    text.append(
        String.format(
            "%-22s %10.3f %10s %14.1f%n",
            "(robotPeriodic total)",
            totalMS / measuredLoops,
            "",
            totalBytes / 1024.0 / measuredLoops));
    return text.toString();
  }

  /** Returns the CPU time that the robot program's process has used, or 0 if it isn't known. */
  private static long processCpuNanos() {
    if (ManagementFactory.getOperatingSystemMXBean()
        instanceof com.sun.management.OperatingSystemMXBean os) {
      return Math.max(0, os.getProcessCpuTime());
    }
    return 0;
  }
}
