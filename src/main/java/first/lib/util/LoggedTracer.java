// inspired by 6328's LoggedTracer class
// (https://github.com/Mechanical-Advantage/RobotCode2025Public)

package first.lib.util;

import java.lang.management.ManagementFactory;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.RobotController;

/**
 * Utility class for logging how long each part of the robot loop takes and, optionally, how much
 * memory it allocates.
 *
 * <p>Robot.robotPeriodic invokes reset at the start of each iteration, and each part of the loop
 * (e.g., a subsystem's periodic method) invokes endPart when it finishes. Each part's time is
 * logged as LoggedTracer/[name]MS. The times are measured with RobotController.getMonotonicTime,
 * because AdvantageKit makes WPILib's other clocks (e.g., Timer.getTimestamp) report the time at
 * which the iteration started, for every call during the iteration, so that a log can be replayed.
 *
 * <p>With allocation tracing enabled (refer to docs/performance.md), the memory that each part
 * allocates is logged as well, as LoggedTracer/[name]AllocatedKB, and the memory allocated by the
 * entire iteration, including AdvantageKit's work between iterations, as
 * LoggedTracer/FullLoopAllocatedKB. LoggedTracer's own logging isn't counted in any part, only in
 * the entire iteration.
 *
 * <p>Allocation tracing is enabled by the allocationTracing system property. A system property is a
 * name=value setting passed to the JVM when the robot program starts (here,
 * -DallocationTracing=true), which the code reads with methods such as Boolean.getBoolean. The
 * -PallocationTracing and -PjvmDiagnostics Gradle options set it, and a simulation benchmark
 * (-PsimBenchmark) enables allocation tracing as well.
 */
public class LoggedTracer {
  private LoggedTracer() {}

  private static final String FULL_LOOP_ALLOCATION_KEY = "LoggedTracer/FullLoopAllocatedKB";
  private static final double BYTES_PER_KB = 1024.0;

  // the JVM's per-thread allocation counter, or null if allocation tracing is disabled
  private static final com.sun.management.ThreadMXBean threads = createAllocationCounter();

  /**
   * The keys under which one part of the loop is logged. They are built once, the first time the
   * part ends, rather than concatenated every iteration.
   */
  private record Keys(String time, String allocation) {
    static Keys forPart(String name) {
      return new Keys("LoggedTracer/" + name + "MS", "LoggedTracer/" + name + "AllocatedKB");
    }
  }

  private static final Map<String, Keys> keys = new HashMap<>();

  private static final double NANOSECONDS_PER_MILLISECOND = 1e6;

  // the time, in nanoseconds, and the memory allocated when the current part started
  private static long startNanos = 0;
  private static long startBytes = 0;

  // the time, in nanoseconds, and the memory allocated when the current iteration started; the time
  // is negative before the first iteration
  private static long loopStartNanos = -1;
  private static long loopStartBytes = 0;

  /**
   * Starts a new iteration of the loop, and its first part. With allocation tracing, logs the
   * memory that the previous iteration allocated.
   */
  public static void reset() {
    long now = RobotController.getMonotonicTime();
    long bytes = allocatedBytes();
    if (loopStartNanos >= 0) {
      long loopBytes = bytes - loopStartBytes;
      if (threads != null) {
        Logger.recordOutput(FULL_LOOP_ALLOCATION_KEY, loopBytes / BYTES_PER_KB);
      }
      LoopBenchmark.endLoop((now - loopStartNanos) / NANOSECONDS_PER_MILLISECOND, loopBytes);
    }
    loopStartNanos = now;
    loopStartBytes = bytes;
    startNanos = now;
    startBytes = allocatedBytes();
  }

  /**
   * Ends the current part of the loop, and starts the next. Logs the time, and with allocation
   * tracing the memory allocated, since the last call to reset or endPart.
   *
   * @param partName the part's name (e.g., the subsystem's name), used in its log keys
   */
  public static void endPart(String partName) {
    long now = RobotController.getMonotonicTime();
    long bytes = allocatedBytes();
    double elapsedMS = (now - startNanos) / NANOSECONDS_PER_MILLISECOND;
    long allocated = bytes - startBytes;

    Keys partKeys = keys.computeIfAbsent(partName, Keys::forPart);
    Logger.recordOutput(partKeys.time(), elapsedMS);
    if (threads != null) {
      Logger.recordOutput(partKeys.allocation(), allocated / BYTES_PER_KB);
    }
    LoopBenchmark.addPart(partName, elapsedMS, allocated);

    // start counting the next part's memory after this method's own logging, so that the logging's
    // allocations aren't counted in any part (its time is counted in the next part)
    startNanos = now;
    startBytes = allocatedBytes();
  }

  /**
   * Returns true if the memory that each part of the loop allocates is being logged.
   *
   * @return true if allocation tracing is enabled
   */
  public static boolean isAllocationTracingEnabled() {
    return threads != null;
  }

  private static long allocatedBytes() {
    return threads != null ? threads.getCurrentThreadAllocatedBytes() : 0;
  }

  /**
   * Returns the JVM's per-thread allocation counter if allocation tracing is enabled and the JVM
   * supports it; otherwise, null.
   */
  private static com.sun.management.ThreadMXBean createAllocationCounter() {
    if (!Boolean.getBoolean("allocationTracing") && !LoopBenchmark.isEnabled()) {
      return null;
    }
    if (ManagementFactory.getThreadMXBean() instanceof com.sun.management.ThreadMXBean bean
        && bean.isThreadAllocatedMemorySupported()) {
      bean.setThreadAllocatedMemoryEnabled(true);
      return bean;
    }
    System.err.println("LoggedTracer: this JVM can't count allocations; allocation tracing is off");
    return null;
  }
}
