// Copyright (c) 2023 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Adapted for 3061-lib

package first.lib.leds;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Seconds;

import first.lib.util.LoggedTracer;
import first.robot.Constants;
import first.robot.Field2d;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.hardware.led.LEDPattern.GradientType;
import org.wpilib.hardware.led.LEDReader;
import org.wpilib.hardware.led.LEDWriter;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Displays the robot's state on its LEDs.
 *
 * <p>Code requests states (see {@link States}) for the entire strip or for a section of it, and the
 * highest-priority requested state is displayed. Each state is displayed with one of WPILib's
 * {@link LEDPattern}s, which are applied to a section of the strip through {@link LEDReader} and
 * {@link LEDWriter} views. So, the same patterns work for any LED hardware that implements {@link
 * #setLEDBuffer(int, int, int, int)} and {@link #getColor(int)}.
 */
public abstract class LEDs extends SubsystemBase {

  private static LEDs instance;

  public static LEDs getInstance() {
    if (instance == null) {
      instance = new LEDsSystemCore();
    }
    return instance;
  }

  /* based on FRC 6995's use of TreeSet to prioritize LED states as shared on CD:
   * https://www.chiefdelphi.com/t/enums-and-subsytem-states/463974/31?u=gcschmit
   */

  private TreeSet<States> fullStates = new TreeSet<>();
  private TreeSet<States> shoulderStates = new TreeSet<>();
  private TreeSet<States> staticStates = new TreeSet<>();
  private TreeSet<States> staticLowStates = new TreeSet<>();
  private TreeSet<States> staticMidStates = new TreeSet<>();
  private TreeSet<States> staticHighStates = new TreeSet<>();

  /**
   * Enum for LED states. Each state displays a pattern on the section of the LED strip for which it
   * was requested.
   *
   * <p>The order of the states in the enum is the priority order for the states. The first state in
   * the enum is the highest priority state.
   *
   * <p>Some states are full-strip only: requesting one for a section requests it for the full strip
   * instead.
   */
  public enum States {
    ESTOPPED(LEDPattern.solid(Color.RED)),
    FALLEN(strobe(Color.WHITE, STROBE_FAST_PERIOD), true),
    AUTO_FADE((LEDs leds, Section section) -> leds.apply(section, leds.autoFadePattern())),
    LOW_BATTERY(LEDPattern.solid(Color.ORANGE)),
    SWAP_BATTERY(strobe(Color.ORANGE, STROBE_SWAP_BATTERY_PERIOD), true),
    DISABLED_DEMO_MODE((LEDs leds, Section section) -> leds.updateToPridePattern(), true),
    NO_AUTO_SELECTED(LEDPattern.solid(Color.YELLOW)),
    DISABLED(LEDs::updateToDisabledPattern),
    AUTO(wave(new Color(255, 127, 0), Color.BLACK, PULSE_PERIOD)),
    ENDGAME_ALERT(strobe(Color.YELLOW, STROBE_SLOW_PERIOD)),
    ELEVATOR_JAMMED(strobe(Color.BLUE, STROBE_SLOW_PERIOD)),
    DRIVE_TO_POSE_CANCELED(strobe(Color.PINK, STROBE_SLOW_PERIOD)),
    EJECTING_GAME_PIECE(strobe(new Color(255, 20, 0), STROBE_SLOW_PERIOD)),
    RELEASING_GAME_PIECE(strobe(Color.GREEN, STROBE_SLOW_PERIOD)),
    AUTO_DRIVING_TO_POSE(wave(new Color(255, 30, 0), Color.BLACK, PULSE_PERIOD)),
    AT_POSE(LEDPattern.solid(Color.GREEN)),
    HAS_GAME_PIECE(LEDPattern.solid(Color.BLUE)),
    INDEXING_GAME_PIECE(strobe(Color.BLUE, STROBE_SLOW_PERIOD)),
    WAITING_FOR_GAME_PIECE(wave(Color.BLUE, new Color(255, 20, 0), WAVE_SLOW_PERIOD)),
    UNTILTING_ROBOT(strobe(Color.RED, STROBE_SLOW_PERIOD)),
    DEFAULT(LEDs::updateToDisabledPattern);

    public final BiConsumer<LEDs, Section> setter;
    public final boolean fullStripOnly;

    private States(BiConsumer<LEDs, Section> setter, boolean fullStripOnly) {
      this.setter = setter;
      this.fullStripOnly = fullStripOnly;
    }

    private States(BiConsumer<LEDs, Section> setter) {
      this(setter, false);
    }

    private States(LEDPattern pattern, boolean fullStripOnly) {
      this((LEDs leds, Section section) -> leds.apply(section, pattern), fullStripOnly);
    }

    private States(LEDPattern pattern) {
      this(pattern, false);
    }
  }

  // robot state tracking
  private int loopCycleCount = 0;
  private boolean assignedAlliance = false;
  private boolean lastEnabledAuto = false;
  private double lastEnabledTime = 0.0;

  private final Notifier loadingNotifier;

  // Constants

  /*
   * The LEDs are a continuous strand. However, we want to model them as two separate strands,
   * where the start and end of the single strand is modeled as the start of each separate strand.
   * This is handled by specifying the length as half the actual length and mirroring the buffer
   * before updating the LEDs.
   */
  protected static final boolean MIRROR_LEDS = true;

  /*
   * The length is a constant, rather than a RobotConfig setting, because the LEDs are created
   * before the robot's config so that the code-loading pattern starts as soon as possible.
   */
  protected static final int ACTUAL_LENGTH = 26;
  protected static final int LENGTH = MIRROR_LEDS ? ACTUAL_LENGTH / 2 : ACTUAL_LENGTH;
  private static final int STATIC_LENGTH = LENGTH / 2;
  private static final int STATIC_SECTION_LENGTH = STATIC_LENGTH / 3;
  private static final int MIN_LOOP_CYCLE_COUNT = 10;

  // pattern periods, in seconds
  private static final double STROBE_FAST_PERIOD = 0.1;
  private static final double STROBE_SLOW_PERIOD = 0.2;
  private static final double STROBE_SWAP_BATTERY_PERIOD = 1.0;
  private static final double BREATH_PERIOD = 1.0;
  private static final double PULSE_PERIOD = 0.5;
  private static final double WAVE_SLOW_PERIOD = 3.0;
  private static final double WAVE_ALLIANCE_PERIOD = 2.0;
  private static final double PRIDE_PERIOD = 5.0;
  private static final int PRIDE_STRIPE_LENGTH = 3;
  private static final double AUTO_FADE_TIME = 2.5; // 3s nominal
  private static final double AUTO_FADE_MAX_TIME = 5.0; // Return to normal

  private static final LEDPattern LOADING_PATTERN =
      LEDPattern.solid(Color.WHITE).breathe(Seconds.of(BREATH_PERIOD));
  private static final LEDPattern RED_ALLIANCE_PATTERN =
      wave(Color.RED, Color.BLACK, WAVE_ALLIANCE_PERIOD);
  private static final LEDPattern BLUE_ALLIANCE_PATTERN =
      wave(Color.BLUE, Color.BLACK, WAVE_ALLIANCE_PERIOD);
  private static final LEDPattern NO_ALLIANCE_PATTERN =
      wave(new Color(255, 30, 0), Color.DARK_BLUE, WAVE_SLOW_PERIOD);
  private static final LEDPattern PRIDE_PATTERN =
      stripes(
          List.of(
              Color.BLACK,
              Color.RED,
              Color.ORANGE_RED,
              Color.YELLOW,
              Color.GREEN,
              Color.BLUE,
              Color.PURPLE,
              Color.BLACK,
              new Color(0.15, 0.3, 1.0),
              Color.DEEP_PINK,
              Color.WHITE,
              Color.DEEP_PINK,
              new Color(0.15, 0.3, 1.0)),
          PRIDE_STRIPE_LENGTH,
          PRIDE_PERIOD);

  // a view of each section of the strip, to which patterns are applied
  private final Map<Section, SectionView> sectionViews = new EnumMap<>(Section.class);

  // display a pattern while the code is loading
  protected LEDs() {
    for (Section section : Section.values()) {
      sectionViews.put(section, new SectionView(section));
    }

    loadingNotifier =
        new Notifier(() -> {
          synchronized (this) {
            apply(Section.FULL, LOADING_PATTERN);
            this.updateLEDs();
          }
        });
    loadingNotifier.startPeriodic(0.02);
  }

  /**
   * Request a state to be displayed on the LEDs. This method will display the state on the entire
   * (full) LED strip if it is the highest priority state.
   *
   * @param state the state to display
   */
  public void requestState(States state) {
    fullStates.add(state);
  }

  /**
   * Request a state to be displayed on the LEDs. This method will display the state on the
   * specified section of the LED strip if it is the highest priority state for that section and for
   * the sections that contain it. A full-strip-only state is requested for the full strip.
   *
   * @param section the section of the LED strip on which to display the state
   * @param state the state to display
   */
  public void requestState(Section section, States state) {
    if (state.fullStripOnly) {
      section = Section.FULL;
    }
    switch (section) {
      case FULL:
        fullStates.add(state);
        break;
      case SHOULDER:
        shoulderStates.add(state);
        break;
      case STATIC:
        staticStates.add(state);
        break;
      case STATIC_LOW:
        staticLowStates.add(state);
        break;
      case STATIC_MID:
        staticMidStates.add(state);
        break;
      case STATIC_HIGH:
        staticHighStates.add(state);
        break;
    }
  }

  @Override
  public synchronized void periodic() {
    // exit during initial cycles
    if (++loopCycleCount < MIN_LOOP_CYCLE_COUNT) {
      return;
    }

    // stop loading notifier if running
    loadingNotifier.stop();

    // the default state is the lowest priority; requesting it for the full strip ensures that every
    // part of the strip has a state to display
    this.requestState(Section.FULL, States.DEFAULT);

    // update internal state
    updateInternalState();

    /*
     * Each part of the strip displays the highest-priority state requested for it or for a section
     * that contains it: the full strip contains the shoulder and static sections, and the static
     * section contains the static low, mid, and high sections.
     */
    States fullState = fullStates.first();
    States shoulderState = higherPriority(fullState, shoulderStates);
    States staticState = higherPriority(fullState, staticStates);
    States staticLowState = higherPriority(staticState, staticLowStates);
    States staticMidState = higherPriority(staticState, staticMidStates);
    States staticHighState = higherPriority(staticState, staticHighStates);

    /*
     * Display each state on the largest section on which it was selected, so that a pattern (e.g.,
     * a wave) spans that section rather than restarting in each part of it.
     */
    boolean staticSame = staticLowState == staticMidState && staticMidState == staticHighState;
    if (staticSame && staticLowState == fullState && shoulderState == fullState) {
      fullState.setter.accept(this, Section.FULL);
    } else {
      shoulderState.setter.accept(this, Section.SHOULDER);
      if (staticSame) {
        staticLowState.setter.accept(this, Section.STATIC);
      } else {
        staticLowState.setter.accept(this, Section.STATIC_LOW);
        staticMidState.setter.accept(this, Section.STATIC_MID);
        staticHighState.setter.accept(this, Section.STATIC_HIGH);
      }
    }

    Logger.recordOutput("LEDS/state", fullState);
    Logger.recordOutput("LEDS/shoulder state", shoulderState);
    Logger.recordOutput("LEDS/static state", staticState);
    Logger.recordOutput("LEDS/low state", staticLowState);
    Logger.recordOutput("LEDS/mid state", staticMidState);
    Logger.recordOutput("LEDS/high state", staticHighState);

    // update LEDs
    this.updateLEDs();

    fullStates.clear();
    shoulderStates.clear();
    staticStates.clear();
    staticLowStates.clear();
    staticMidStates.clear();
    staticHighStates.clear();

    // Record cycle time
    LoggedTracer.endPart("LEDs");
  }

  /**
   * Returns the higher-priority of the specified state and the highest-priority requested state.
   *
   * @param state a state
   * @param requestedStates the requested states, which may be empty
   * @return the higher-priority state
   */
  private static States higherPriority(States state, TreeSet<States> requestedStates) {
    if (requestedStates.isEmpty() || state.compareTo(requestedStates.first()) <= 0) {
      return state;
    }
    return requestedStates.first();
  }

  private void updateToDisabledPattern(Section section) {
    if (assignedAlliance) {
      if (Field2d.getInstance().getAlliance() == Alliance.RED) {
        apply(section, RED_ALLIANCE_PATTERN);
      } else {
        apply(section, BLUE_ALLIANCE_PATTERN);
      }
    } else {
      apply(section, NO_ALLIANCE_PATTERN);
    }
  }

  private void updateToPridePattern() {
    apply(Section.FULL, PRIDE_PATTERN);
    switch (Field2d.getInstance().getAlliance()) {
      case RED:
        apply(Section.STATIC_LOW, LEDPattern.solid(Color.RED));
        break;
      case BLUE:
        apply(Section.STATIC_LOW, LEDPattern.solid(Color.BLUE));
        break;
      default:
        break;
    }
  }

  /**
   * Returns a pattern that lights a portion of the strip in green that shrinks to nothing over the
   * auto fade time after the robot is disabled at the end of auto.
   *
   * @return the auto fade pattern
   */
  private LEDPattern autoFadePattern() {
    return LEDPattern.solid(Color.GREEN)
        .mask(
            LEDPattern.progressMaskLayer(
                () -> 1.0 - ((Timer.getTimestamp() - lastEnabledTime) / AUTO_FADE_TIME)));
  }

  private void updateInternalState() {
    // check for alliance assignment when connected to FMS
    if (RobotState.isFMSAttached()) {
      assignedAlliance = true;
    } else {
      assignedAlliance = false;
    }

    // Update based on robot state
    if (RobotBase.isDisabled()) { // FIXME: should isDisabled be invoked on RobotBase or RobotState?
      this.requestState(States.DISABLED);
      if (lastEnabledAuto && Timer.getTimestamp() - lastEnabledTime < AUTO_FADE_MAX_TIME) {
        this.requestState(States.AUTO_FADE);
      }
    } else {
      lastEnabledAuto = RobotBase.isAutonomous();
      lastEnabledTime = Timer.getTimestamp();

      if (RobotBase.isAutonomous()) {
        this.requestState(States.AUTO);
      }
    }

    // Update estop state
    if (RobotState.isEStopped()) {
      this.requestState(States.ESTOPPED);
    }

    // update for demo mode
    if (Constants.DEMO_MODE && RobotBase.isDisabled()) {
      this.requestState(States.DISABLED_DEMO_MODE);
    }
  }

  protected abstract void updateLEDs();

  /**
   * Sets the color of the specified LED in the buffer that is sent to the LEDs. The color is given
   * as its components, rather than as a Color, so that setting every LED each iteration doesn't
   * create an object for each one.
   *
   * @param index the index of the LED
   * @param red the red component of the color (0 to 255)
   * @param green the green component of the color (0 to 255)
   * @param blue the blue component of the color (0 to 255)
   */
  protected abstract void setLEDBuffer(int index, int red, int green, int blue);

  public abstract Color8Bit getColor(int index);

  /**
   * Applies the specified pattern to the specified section of the LED strip.
   *
   * @param section the section of the LED strip
   * @param pattern the pattern to apply
   */
  private void apply(Section section, LEDPattern pattern) {
    pattern.applyTo(sectionViews.get(section));
  }

  /**
   * Returns a pattern that alternates between the specified color and off.
   *
   * @param color the color
   * @param periodSecs the time for one on/off cycle, in seconds
   * @return the strobe pattern
   */
  private static LEDPattern strobe(Color color, double periodSecs) {
    return LEDPattern.solid(color).blink(Seconds.of(periodSecs / 2.0));
  }

  /**
   * Returns a pattern that blends from one color to another and back along the section and scrolls
   * toward the end of the section.
   *
   * @param c1 the first color
   * @param c2 the second color
   * @param periodSecs the time for the pattern to scroll the length of the section, in seconds
   * @return the wave pattern
   */
  private static LEDPattern wave(Color c1, Color c2, double periodSecs) {
    return LEDPattern.gradient(GradientType.CONTINUOUS, c1, c2)
        .scrollAtRelativeVelocity(Hertz.of(1.0 / periodSecs));
  }

  /**
   * Returns a pattern of stripes of the specified colors that scrolls along the section. Unlike
   * WPILib's patterns, the stripes have a fixed length in LEDs; so, the full set of stripes may be
   * longer than the section.
   *
   * @param colors the colors of the stripes
   * @param stripeLength the length of each stripe, in LEDs
   * @param periodSecs the time for all of the stripes to scroll past, in seconds
   * @return the stripes pattern
   */
  private static LEDPattern stripes(List<Color> colors, int stripeLength, double periodSecs) {
    return (reader, writer) -> {
      int offset =
          (int) (Timer.getTimestamp() % periodSecs / periodSecs * stripeLength * colors.size());
      for (int i = 0; i < reader.getLength(); i++) {
        int colorIndex =
            (int) (Math.floor((double) (i - offset) / stripeLength) + colors.size())
                % colors.size();
        writer.setLED(i, colors.get(colors.size() - 1 - colorIndex));
      }
    };
  }

  /** A view of a section of the LED strip, to which WPILib's LED patterns can be applied. */
  private class SectionView implements LEDReader, LEDWriter {
    private final int start;
    private final int length;

    private SectionView(Section section) {
      this.start = section.start();
      this.length = section.end() - section.start();
    }

    @Override
    public int getLength() {
      return length;
    }

    @Override
    public int getRed(int index) {
      return getColor(start + index).red;
    }

    @Override
    public int getGreen(int index) {
      return getColor(start + index).green;
    }

    @Override
    public int getBlue(int index) {
      return getColor(start + index).blue;
    }

    @Override
    public void setRGB(int index, int r, int g, int b) {
      setLEDBuffer(start + index, r, g, b);
    }
  }

  public enum Section {
    FULL,
    SHOULDER,
    STATIC,
    STATIC_LOW,
    STATIC_MID,
    STATIC_HIGH;

    private int start() {
      switch (this) {
        case STATIC:
          return 0;
        case SHOULDER:
          return STATIC_LENGTH;
        case FULL:
          return 0;
        case STATIC_LOW:
          return 0;
        case STATIC_MID:
          return STATIC_SECTION_LENGTH;
        case STATIC_HIGH:
          return STATIC_LENGTH - STATIC_SECTION_LENGTH;
        default:
          return 0;
      }
    }

    private int end() {
      switch (this) {
        case STATIC:
          return STATIC_LENGTH;
        case SHOULDER:
          return LENGTH;
        case FULL:
          return LENGTH;
        case STATIC_LOW:
          return STATIC_SECTION_LENGTH;
        case STATIC_MID:
          return STATIC_LENGTH - STATIC_SECTION_LENGTH;
        case STATIC_HIGH:
          return STATIC_LENGTH;
        default:
          return LENGTH;
      }
    }
  }
}
