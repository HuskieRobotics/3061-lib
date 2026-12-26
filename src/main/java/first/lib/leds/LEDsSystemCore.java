package first.lib.leds;

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLED.ColorOrder;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.util.Color8Bit;

/**
 * Drives an addressable LED strip (e.g., WS2812B) connected to one of SystemCore's SMART I/O ports
 * using WPILib's AddressableLED class.
 *
 * <p>The port, color order, and length are constants rather than RobotConfig settings because the
 * LEDs are created before the robot's config so that the code-loading pattern starts as soon as
 * possible.
 *
 * <p>SystemCore drives all addressable LED strips from one shared buffer of up to 1024 LEDs. This
 * class uses the start of that buffer; if another AddressableLED is ever added, it must call
 * setStart() with a position after this strip's LEDs.
 *
 * <p>SystemCore's LED timing is fixed, and output is continuous once the length and data are set;
 * so, there is no bit timing to configure and no start() or stop().
 */
public class LEDsSystemCore extends LEDs {

  // the SMART I/O port to which the LED strip's data line is connected
  private static final int SMART_IO_PORT = 0;

  /*
   * The order in which the LED strip expects color data. The buffer always holds RGB colors, and
   * WPILib reorders them to this order when the data is sent. WS2812B strips use GRB.
   */
  private static final ColorOrder COLOR_ORDER = ColorOrder.GRB;

  private final AddressableLED leds;
  private final AddressableLEDBuffer buffer;

  protected LEDsSystemCore() {
    leds = new AddressableLED(SMART_IO_PORT);
    buffer = new AddressableLEDBuffer(ACTUAL_LENGTH);

    leds.setColorOrder(COLOR_ORDER);
    // setting the length is expensive; so, it is only set once
    leds.setLength(ACTUAL_LENGTH);
    leds.setData(buffer);
  }

  @Override
  protected void updateLEDs() {
    leds.setData(buffer);
  }

  @Override
  protected void setLEDBuffer(int index, int red, int green, int blue) {
    buffer.setRGB(index, red, green, blue);
    if (MIRROR_LEDS) {
      buffer.setRGB(ACTUAL_LENGTH - index - 1, red, green, blue);
    }
  }

  @Override
  public Color8Bit getColor(int index) {
    return new Color8Bit(buffer.getLED(index));
  }
}
