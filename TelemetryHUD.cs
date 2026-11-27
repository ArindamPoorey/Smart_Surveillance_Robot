using UnityEngine;
using UnityEngine.UI;

public class TelemetryHUD : MonoBehaviour
{
    public HeadTiltController servoController;
    public RobotCameraFeed videoController;
    public Text hudText; // drag a UI Text element here

    void Update()
    {
        if (hudText == null) return;

        string servoStatus = servoController.isConnected ? "OK" : "DISCONNECTED";
        string videoStatus = videoController.videoConnected ? "OK" : "DISCONNECTED";

        hudText.text =
            $"Video: {videoStatus}  |  FPS: {videoController.currentFps:F1}\n" +
            $"Servo: {servoStatus}  |  RTT: {servoController.lastRttMs:F0} ms";

        hudText.color = (servoController.isConnected && videoController.videoConnected)
            ? Color.green : Color.red;
    }
}