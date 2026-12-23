package org.firstinspires.ftc.teamcode.biobuzzTest;

import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.HashMap;

@TeleOp
public class LidarUSBInfo extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        UsbManager usbManager =
                (UsbManager) hardwareMap.appContext
                        .getSystemService(android.content.Context.USB_SERVICE);

        HashMap<String, UsbDevice> devices = usbManager.getDeviceList();

        telemetry.addData("USB Devices", devices.size());

        for (UsbDevice device : devices.values()) {

            telemetry.addData(
                    "Device",
                    "%s VID=0x%04X PID=0x%04X",
                    device.getDeviceName(),
                    device.getVendorId(),
                    device.getProductId()
            );

            telemetry.addData(
                    "Interfaces",
                    device.getInterfaceCount()
            );

            for (int i = 0; i < device.getInterfaceCount(); i++) {

                UsbInterface iface = device.getInterface(i);

                telemetry.addData(
                        "Interface " + i,
                        "class=%d subclass=%d protocol=%d endpoints=%d",
                        iface.getInterfaceClass(),
                        iface.getInterfaceSubclass(),
                        iface.getInterfaceProtocol(),
                        iface.getEndpointCount()
                );

                for (int j = 0; j < iface.getEndpointCount(); j++) {

                    UsbEndpoint endpoint = iface.getEndpoint(j);

                    String direction =
                            endpoint.getDirection() == UsbConstants.USB_DIR_IN
                                    ? "IN"
                                    : "OUT";

                    String type;

                    switch (endpoint.getType()) {
                        case UsbConstants.USB_ENDPOINT_XFER_CONTROL:
                            type = "CONTROL";
                            break;
                        case UsbConstants.USB_ENDPOINT_XFER_ISOC:
                            type = "ISO";
                            break;
                        case UsbConstants.USB_ENDPOINT_XFER_BULK:
                            type = "BULK";
                            break;
                        case UsbConstants.USB_ENDPOINT_XFER_INT:
                            type = "INTERRUPT";
                            break;
                        default:
                            type = "UNKNOWN";
                    }

                    telemetry.addData(
                            "Endpoint " + i + "/" + j,
                            "address=0x%02X direction=%s type=%s maxPacket=%d",
                            endpoint.getAddress(),
                            direction,
                            type,
                            endpoint.getMaxPacketSize()
                    );
                }
            }
        }

        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            idle();
        }
    }
}