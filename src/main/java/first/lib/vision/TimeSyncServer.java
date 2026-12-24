// Ported to Java from PhotonVision's time sync server for Python,
// photon-lib/py/photonlibpy/timesync/time_sync_server.py in
// https://github.com/PhotonVision/photonvision, which is under the following license:
//
// MIT License
//
// Copyright (c) PhotonVision
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.lib.vision;

import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.function.LongSupplier;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.networktables.NetworkTablesJNI;

/**
 * A server for PhotonVision's time sync protocol, which a coprocessor (e.g., Northstar) uses to
 * measure, again and again, the difference between its clock and the robot's.
 *
 * <p>The coprocessor sends a ping, a UDP datagram of 10 bytes: the protocol's version (1), the
 * message's ID (1, for a ping), and the coprocessor's time (8 bytes). The server answers with a
 * pong of 18 bytes: the version, the message's ID (2, for a pong), the coprocessor's time from the
 * ping, and the robot's time (8 bytes). All values are little-endian. The robot's time is
 * NetworkTables' time, in nanoseconds, which is the clock that NetworkTables' clients sync to;
 * PhotonLib's server uses the same clock.
 *
 * <p>The server answers pings on a thread of its own, so that the robot's loop doesn't delay the
 * answers.
 */
public final class TimeSyncServer {
  /** The UDP port on which coprocessors expect the robot's time sync server. */
  public static final int PORT = 5810;

  static final byte VERSION = 1;
  static final byte PING_ID = 1;
  static final byte PONG_ID = 2;
  static final int PING_SIZE = 10;
  static final int PONG_SIZE = 18;

  // larger than a ping so that a longer datagram is noticed rather than cut to a ping's size
  private static final int RECEIVE_BUFFER_SIZE = 64;

  private static TimeSyncServer instance;

  private final int port;
  private final LongSupplier robotTimeNanos;
  private DatagramSocket socket;
  private Thread thread;

  /**
   * Returns the robot's time sync server, which answers on PORT with NetworkTables' time. Call
   * start to start it.
   *
   * @return the robot's time sync server
   */
  public static synchronized TimeSyncServer getInstance() {
    if (instance == null) {
      instance = new TimeSyncServer(PORT, NetworkTablesJNI::now);
    }
    return instance;
  }

  /**
   * Creates a time sync server that isn't yet started.
   *
   * @param port the UDP port on which to answer pings; 0 to use any free port (refer to getPort)
   * @param robotTimeNanos supplies the robot's time, in nanoseconds, for each pong
   */
  TimeSyncServer(int port, LongSupplier robotTimeNanos) {
    this.port = port;
    this.robotTimeNanos = robotTimeNanos;
  }

  /**
   * Starts answering pings, unless the server is already started. If the port can't be opened
   * (e.g., another program is using it), an error is reported to the Driver Station, and the
   * coprocessors can't sync their clocks to the robot's.
   */
  public synchronized void start() {
    if (socket != null) {
      return;
    }

    try {
      // listen on every network interface, as PhotonVision's servers do
      socket = new DatagramSocket(new InetSocketAddress(port));
    } catch (SocketException e) {
      DriverStationErrors.reportError(
          "[TimeSyncServer] can't open UDP port "
              + port
              + ", so coprocessors can't sync their clocks to the robot's: "
              + e.getMessage(),
          false);
      return;
    }

    DatagramSocket serverSocket = socket;
    thread = new Thread(() -> serve(serverSocket), "TimeSyncServer");
    thread.setDaemon(true);
    thread.start();
  }

  /** Stops answering pings and closes the port, unless the server is already stopped. */
  public synchronized void stop() {
    if (socket == null) {
      return;
    }

    // closing the socket makes the thread's receive throw, which ends the thread
    socket.close();
    try {
      thread.join();
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
    socket = null;
    thread = null;
  }

  /**
   * Returns the UDP port on which the server answers pings.
   *
   * @return the server's port, or -1 if the server isn't started
   */
  public synchronized int getPort() {
    return socket == null ? -1 : socket.getLocalPort();
  }

  private void serve(DatagramSocket serverSocket) {
    // the buffers are reused for every ping and pong, so that answering doesn't create garbage
    byte[] pingBytes = new byte[RECEIVE_BUFFER_SIZE];
    ByteBuffer ping = ByteBuffer.wrap(pingBytes).order(ByteOrder.LITTLE_ENDIAN);
    DatagramPacket pingPacket = new DatagramPacket(pingBytes, pingBytes.length);
    ByteBuffer pong = ByteBuffer.allocate(PONG_SIZE).order(ByteOrder.LITTLE_ENDIAN);
    DatagramPacket pongPacket = new DatagramPacket(pong.array(), PONG_SIZE);

    while (!serverSocket.isClosed()) {
      try {
        pingPacket.setLength(pingBytes.length);
        serverSocket.receive(pingPacket);

        // ignore anything that isn't a ping
        if (pingPacket.getLength() != PING_SIZE
            || ping.get(0) != VERSION
            || ping.get(1) != PING_ID) {
          continue;
        }

        // read the robot's time as late as possible, so that it's as close as possible to the
        // middle of the coprocessor's round trip
        pong.clear();
        pong.put(VERSION).put(PONG_ID).putLong(ping.getLong(2)).putLong(robotTimeNanos.getAsLong());
        pongPacket.setSocketAddress(pingPacket.getSocketAddress());
        serverSocket.send(pongPacket);
      } catch (IOException e) {
        // the socket was closed (refer to stop), or one datagram couldn't be received or sent; in
        // the latter case, the coprocessor pings again
      }
    }
  }
}
