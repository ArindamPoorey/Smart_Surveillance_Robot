using UnityEngine;
using NativeWebSocket;
using System.Collections;

public class HeadTiltController : MonoBehaviour
{
    public Transform headTransform;
    public string serverUrl = "ws://192.168.1.141:8001/ws";
    public float sendInterval = 0.05f;
    public float reconnectDelay = 2f;
    public float minAngleChangeToSend = 1.0f;

    // Telemetry
    public float lastRttMs = 0f;
    public bool isConnected = false;

    private WebSocket ws;
    private float timer = 0f;
    private bool isConnecting = false;

    private float lastSentPan = -999f;
    private float lastSentTilt = -999f;

    private float sendTimestamp = 0f;
    private bool awaitingAck = false;

    async void Start()
    {
        await ConnectWebSocket();
    }

    async System.Threading.Tasks.Task ConnectWebSocket()
    {
        if (isConnecting) return;
        isConnecting = true;

        ws = new WebSocket(serverUrl);
        ws.OnOpen += () =>
        {
            Debug.Log("Servo WebSocket connected");
            isConnecting = false;
            isConnected = true;

            _ = ws.SendText("90.0,90.0");
            lastSentPan = 90f;
            lastSentTilt = 90f;
        };

        ws.OnMessage += (bytes) =>
        {
            if (awaitingAck)
            {
                lastRttMs = (Time.realtimeSinceStartup - sendTimestamp) * 1000f;
                awaitingAck = false;
            }
        };

        ws.OnError += (e) =>
        {
            Debug.LogWarning("Servo WebSocket error: " + e);
        };

        ws.OnClose += (e) =>
        {
            Debug.LogWarning("Servo WebSocket closed — will attempt reconnect");
            isConnecting = false;
            isConnected = false;
            StartCoroutine(ReconnectAfterDelay());
        };

        try
        {
            await ws.Connect();
        }
        catch (System.Exception e)
        {
            Debug.LogWarning("Servo WebSocket connect failed: " + e.Message);
            isConnecting = false;
            isConnected = false;
            StartCoroutine(ReconnectAfterDelay());
        }
    }

    IEnumerator ReconnectAfterDelay()
    {
        yield return new WaitForSeconds(reconnectDelay);
        _ = ConnectWebSocket();
    }

    void Update()
    {
        if (ws != null)
        {
#if !UNITY_WEBGL || UNITY_EDITOR
            ws.DispatchMessageQueue();
#endif
        }

        timer += Time.deltaTime;
        if (timer >= sendInterval)
        {
            timer = 0f;
            SendPanTilt();
        }
    }

    void SendPanTilt()
    {
        if (ws == null || ws.State != WebSocketState.Open) return;

        try
        {
            Vector3 euler = headTransform.eulerAngles;
            float pitch = euler.x;
            float yaw = euler.y;

            if (pitch > 180f) pitch -= 360f;
            if (yaw > 180f) yaw -= 360f;

            float tiltAngle = Mathf.Clamp(90f - pitch, 0f, 180f);
            float panAngle = Mathf.Clamp(90f - yaw, 0f, 180f);

            bool panChanged = Mathf.Abs(panAngle - lastSentPan) >= minAngleChangeToSend;
            bool tiltChanged = Mathf.Abs(tiltAngle - lastSentTilt) >= minAngleChangeToSend;

            if (!panChanged && !tiltChanged) return;

            ws.SendText(panAngle.ToString("F1") + "," + tiltAngle.ToString("F1"));
            sendTimestamp = Time.realtimeSinceStartup;
            awaitingAck = true;

            lastSentPan = panAngle;
            lastSentTilt = tiltAngle;
        }
        catch (System.Exception e)
        {
            Debug.LogWarning("Failed to send servo command: " + e.Message);
        }
    }

    private async void OnApplicationQuit()
    {
        if (ws != null && ws.State == WebSocketState.Open)
        {
            await ws.SendText("90.0,90.0");
            await ws.Close();
        }
    }
}