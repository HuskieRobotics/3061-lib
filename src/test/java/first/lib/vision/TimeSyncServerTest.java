package first.lib.vision;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicLong;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests that TimeSyncServer answers pings as PhotonVision's time sync servers do. The messages are
 * built by hand from the layout in Northstar's client and PhotonVision's servers (version, message
 * ID, then 8-byte times, little-endian), rather than from TimeSyncServer's constants, so that a
 * mistake in those constants isn't repeated here.
 */
class TimeSyncServerTest {
  // a time with its top bit set, which a ping's unsigned client time can have; the server must
  // echo it unchanged
  private static final long CLIENT_TIME = 0x8123_4567_89AB_CDEFL;
  private static final long ROBOT_TIME_NANOS = 123_456_789_012L;

  // long enough for a reply on the same computer, short enough that a missing reply fails quickly
  private static final int RECEIVE_TIMEOUT_MS = 2000;

  private final AtomicLong robotTimeNanos = new AtomicLong(ROBOT_TIME_NANOS);
  private TimeSyncServer server;
  private DatagramSocket client;

  @BeforeEach
  void setUp() throws IOException {
    // use any free port, so that the test doesn't conflict with a server on the usual port
    server = new TimeSyncServer(0, robotTimeNanos::get);
    server.start();
    client = new DatagramSocket();
    client.setSoTimeout(RECEIVE_TIMEOUT_MS);
  }

  @AfterEach
  void tearDown() {
    client.close();
    server.stop();
  }

  @Test
  void answersAPingWithTheClientsTimeAndTheRobotsTime() throws IOException {
    send(ping(1, 1, CLIENT_TIME));

    ByteBuffer pong = receive();
    assertEquals(18, pong.limit());
    assertEquals(1, pong.get(0)); // version
    assertEquals(2, pong.get(1)); // pong
    assertEquals(CLIENT_TIME, pong.getLong(2));
    assertEquals(ROBOT_TIME_NANOS, pong.getLong(10));
  }

  @Test
  void readsTheRobotsTimeForEachPong() throws IOException {
    send(ping(1, 1, 1L));
    assertEquals(ROBOT_TIME_NANOS, receive().getLong(10));

    robotTimeNanos.set(ROBOT_TIME_NANOS + 1_000_000_000L);
    send(ping(1, 1, 2L));
    assertEquals(ROBOT_TIME_NANOS + 1_000_000_000L, receive().getLong(10));
  }

  @Test
  void ignoresDatagramsThatArentPings() throws IOException {
    // too short, too long, the wrong version, and a pong rather than a ping
    send(new byte[9]);
    byte[] tooLong = new byte[11];
    System.arraycopy(ping(1, 1, 1L), 0, tooLong, 0, 10);
    send(tooLong);
    send(ping(2, 1, 2L));
    send(ping(1, 2, 3L));
    send(ping(1, 1, 4L));

    // the server answers datagrams in the order they arrive, so the first answer is to the only
    // ping, and the server is still running after the others
    assertEquals(4L, receive().getLong(2));
  }

  @Test
  void startingAgainKeepsAnswering() throws IOException {
    int port = server.getPort();
    server.start();

    assertEquals(port, server.getPort());
    send(ping(1, 1, CLIENT_TIME));
    assertEquals(CLIENT_TIME, receive().getLong(2));
  }

  @Test
  void stoppingClosesThePort() {
    int port = server.getPort();
    server.stop();

    assertEquals(-1, server.getPort());
    assertDoesNotThrow(() -> new DatagramSocket(new InetSocketAddress(port)).close());
  }

  /** Returns a ping with the specified version, message ID, and client time. */
  private static byte[] ping(int version, int messageId, long clientTime) {
    return ByteBuffer.allocate(10)
        .order(ByteOrder.LITTLE_ENDIAN)
        .put((byte) version)
        .put((byte) messageId)
        .putLong(clientTime)
        .array();
  }

  private void send(byte[] datagram) throws IOException {
    client.send(
        new DatagramPacket(
            datagram, datagram.length, InetAddress.getLoopbackAddress(), server.getPort()));
  }

  /** Returns the next datagram that the server sends, in little-endian order. */
  private ByteBuffer receive() throws IOException {
    byte[] buffer = new byte[64];
    DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
    client.receive(packet);
    return ByteBuffer.wrap(Arrays.copyOf(buffer, packet.getLength()))
        .order(ByteOrder.LITTLE_ENDIAN);
  }
}
