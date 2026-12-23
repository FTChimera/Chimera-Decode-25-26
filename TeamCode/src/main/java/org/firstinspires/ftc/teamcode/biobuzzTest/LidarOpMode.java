package org.firstinspires.ftc.teamcode.biobuzzTest;

import android.app.PendingIntent;
import android.content.Context;
import android.content.Intent;
import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Arrays;
import java.util.HashMap;

@TeleOp
public class LidarOpMode extends LinearOpMode {
    private UsbManager usbManager;
    private UsbDevice lidarDevice;
    private UsbDeviceConnection connection;

    private static final int CP210X_IFC_ENABLE = 0x00;
    private static final int CP210X_SET_LINE_CTL = 0x03;
    private static final int CP210X_SET_MHS = 0x07;
    private static final int CP210X_SET_BAUDRATE = 0x1E;

    private static final int UART_ENABLE = 0x0001;
    private static final int LINE_CTL_8N1 = 0x0800;

    private static final int CONTROL_DTR = 0x0001;
    private static final int CONTROL_RTS = 0x0002;
    private static final int CONTROL_WRITE_DTR = 0x0100;
    private static final int CONTROL_WRITE_RTS = 0x0200;
    private final byte[] lidarPacketBuffer = new byte[2048];
    private int lidarPacketSize = 0;

    private double latestDistanceMm = Double.NaN;
    private double latestAngleDeg = Double.NaN;
    private final double[] lidarDistances = new double[360];
    private boolean configureCP210x(int baudRate) {

        // Enable UART
        int result = connection.controlTransfer(
                0x41,
                CP210X_IFC_ENABLE,
                UART_ENABLE,
                0,
                null,
                0,
                1000
        );

        if (result < 0) return false;

        // Set baud rate
        byte[] baud = new byte[]{
                (byte) (baudRate & 0xFF),
                (byte) ((baudRate >> 8) & 0xFF),
                (byte) ((baudRate >> 16) & 0xFF),
                (byte) ((baudRate >> 24) & 0xFF)
        };

        result = connection.controlTransfer(
                0x41,
                CP210X_SET_BAUDRATE,
                0,
                0,
                baud,
                baud.length,
                1000
        );

        if (result < 0) return false;

        // 8 data bits, no parity, 1 stop bit
        result = connection.controlTransfer(
                0x41,
                CP210X_SET_LINE_CTL,
                LINE_CTL_8N1,
                0,
                null,
                0,
                1000
        );

        if (result < 0) return false;

        // Enable DTR and RTS
        result = connection.controlTransfer(
                0x41,
                CP210X_SET_MHS,
                CONTROL_WRITE_DTR |
                        CONTROL_DTR |
                        CONTROL_WRITE_RTS |
                        CONTROL_RTS,
                0,
                null,
                0,
                1000
        );

        return result >= 0;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        // Initialize Android USB Manager Service
        Context context = hardwareMap.appContext;
        usbManager = (UsbManager) context.getSystemService(Context.USB_SERVICE);

        telemetry.addData("Status", "Scanning USB Ports...");
        telemetry.update();

        // 1. Locate the Lidar USB Board
        HashMap<String, UsbDevice> deviceList = usbManager.getDeviceList();
        for (UsbDevice device : deviceList.values()) {
            if (device.getVendorId() == 0x10C4 &&
                    device.getProductId() == 0xEA60) {
                lidarDevice = device;
                break;
            }
        }

        if (lidarDevice == null) {
            telemetry.addData("Error", "LiDAR USB Board Not Detected. Check your USB-C cable connection.");
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addData("Found Device", "VID: " + Integer.toHexString(lidarDevice.getVendorId()));
        telemetry.update();

        // 2. Request Android Permission if not granted
        if (!usbManager.hasPermission(lidarDevice)) {
            PendingIntent permissionIntent = PendingIntent.getBroadcast(context, 0, new Intent("com.android.example.USB_PERMISSION"), PendingIntent.FLAG_MUTABLE | PendingIntent.FLAG_NO_CREATE);
            usbManager.requestPermission(lidarDevice, permissionIntent);
            telemetry.addData("Permission", "Requested. Look at the Driver Station / Robot Controller screen to accept.");
            telemetry.update();

        }

        waitForStart();

        // 3. Open Connection & Setup Communication Interfaces
        if (usbManager.hasPermission(lidarDevice)) {
            connection = usbManager.openDevice(lidarDevice);
            if (connection != null) {
                // Claim interface 0 for raw data reads
                connection.claimInterface(lidarDevice.getInterface(0), true);

                // Configure Baud Rate (Studica T-Mini defaults to 115200) via standard USB CDC control transfers
                // 0x21: SET_LINE_CODING command
                if (!configureCP210x(115200)) {
                    telemetry.addData("Error", "Failed to configure CP210x");
                    telemetry.update();
                    return;
                }

                telemetry.addData("CP210x", "115200 8N1 configured");
                telemetry.update();
            }
        }


        byte[] readBuffer = new byte[64];
        Arrays.fill(lidarDistances, Double.NaN);
        while (opModeIsActive() && connection != null) {
            // Read raw bytes over the USB Bulk endpoint
            UsbInterface usbInterface = lidarDevice.getInterface(0);

            if (!connection.claimInterface(usbInterface, true)) {
                telemetry.addData("Error", "Failed to claim interface 0");
                telemetry.update();
                return;
            }

            UsbEndpoint inEndpoint = null;
            UsbEndpoint outEndpoint = null;

            for (int i = 0; i < usbInterface.getEndpointCount(); i++) {
                UsbEndpoint endpoint = usbInterface.getEndpoint(i);

                if (endpoint.getType() == UsbConstants.USB_ENDPOINT_XFER_BULK) {
                    if (endpoint.getDirection() == UsbConstants.USB_DIR_IN) {
                        inEndpoint = endpoint;
                    } else {
                        outEndpoint = endpoint;
                    }
                }
            }

            telemetry.addData("IN Endpoint", inEndpoint);
            telemetry.addData("OUT Endpoint", outEndpoint);
            telemetry.update();
            int bytesRead = connection.bulkTransfer(
                    inEndpoint, // Out/In Endpoint index depends on driver chip
                    readBuffer,
                    readBuffer.length,
                    100 // Timeout in ms
            );

            if (bytesRead > 0) {
                if (bytesRead > 0) {
                    processLidarBytes(readBuffer, bytesRead);
                }
            } else {
                telemetry.addData("Status", "Lidar connected but idle. Ensure it has 5V power.");
            }
            telemetry.addData("Distance at 0", getDistanceAtAngle(0));
            telemetry.update();
            idle();
        }

        // Clean up connections on stop
        if (connection != null) {
            connection.releaseInterface(lidarDevice.getInterface(0));
            connection.close();
        }
    }
    private void processLidarBytes(byte[] data, int length) {

        for (int i = 0; i < length; i++) {

            // Add byte to persistent buffer
            if (lidarPacketSize < lidarPacketBuffer.length) {
                lidarPacketBuffer[lidarPacketSize++] = data[i];
            } else {
                lidarPacketSize = 0;
                continue;
            }

            // Keep searching until we have the AA 55 header
            while (lidarPacketSize >= 2 &&
                    ((lidarPacketBuffer[0] & 0xFF) != 0xAA ||
                            (lidarPacketBuffer[1] & 0xFF) != 0x55)) {

                System.arraycopy(
                        lidarPacketBuffer, 1,
                        lidarPacketBuffer, 0,
                        --lidarPacketSize
                );
            }

            // Need at least the 10-byte packet header
            if (lidarPacketSize < 10)
                continue;

            int sampleCount = lidarPacketBuffer[3] & 0xFF;

            // Complete packet length:
            // AA 55 + CT + LSN + FSA + LSA + CS + samples
            int packetLength = 10 + sampleCount * 3;

            if (lidarPacketSize < packetLength)
                continue;

            // Extract start/end angles
            int fsa =
                    (lidarPacketBuffer[4] & 0xFF) |
                            ((lidarPacketBuffer[5] & 0xFF) << 8);

            int lsa =
                    (lidarPacketBuffer[6] & 0xFF) |
                            ((lidarPacketBuffer[7] & 0xFF) << 8);

            double startAngle = fsa / 64.0;
            double endAngle = lsa / 64.0;

            if (endAngle < startAngle)
                endAngle += 360.0;

            // Extract every distance sample
            for (int sample = 0; sample < sampleCount; sample++) {

                int index = 10 + sample * 3;

                int b0 = lidarPacketBuffer[index] & 0xFF;
                int b1 = lidarPacketBuffer[index + 1] & 0xFF;
                int b2 = lidarPacketBuffer[index + 2] & 0xFF;

                int raw = b0 | (b1 << 8) | (b2 << 16);

                // Lower 20 bits = distance
                int distanceRaw = raw & 0xFFFFF;

                // T-Mini distance resolution is 0.25 mm
                double distanceMm = distanceRaw / 4.0;

                // Calculate angle of this sample
                double angle;

                if (sampleCount <= 1) {
                    angle = startAngle;
                } else {
                    angle = startAngle +
                            (endAngle - startAngle)
                                    * sample / (sampleCount - 1);
                }

                angle %= 360.0;

                // Ignore invalid measurements
                if (distanceMm >= 50 && distanceMm <= 12000) {

                    latestDistanceMm = distanceMm;
                    latestAngleDeg = angle;
                    lidarDistances[(int) Math.round(angle) % 360] = distanceMm;

                    telemetry.addData(
                            "LiDAR",
                            "%.1f mm @ %.1f°",
                            distanceMm,
                            angle
                    );
                }
            }

            telemetry.addData("Samples", sampleCount);

            // Remove this complete packet from the buffer
            int remaining = lidarPacketSize - packetLength;

            System.arraycopy(
                    lidarPacketBuffer,
                    packetLength,
                    lidarPacketBuffer,
                    0,
                    remaining
            );

            lidarPacketSize = remaining;
        }
    }
    private double getDistanceAtAngle(double targetAngle) {
        targetAngle = ((targetAngle % 360) + 360) % 360;

        double bestDistance = Double.NaN;
        double smallestDifference = Double.MAX_VALUE;

        for (int i = 0; i < 360; i++) {
            double distance = lidarDistances[i];

            if (Double.isNaN(distance))
                continue;

            double difference = Math.abs(i - targetAngle);

            // Account for 0°/360° wrapping
            difference = Math.min(difference, 360 - difference);

            if (difference < smallestDifference) {
                smallestDifference = difference;
                bestDistance = distance;
            }
        }

        return bestDistance;
    }
}
