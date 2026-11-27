using UnityEngine;
using System.Net;
using System.IO;
using System.Threading;
using System.Collections.Generic;

public class RobotCameraFeed : MonoBehaviour
{
    public string streamUrl = "http://10.203.50.209:8000/stream";
    public Renderer targetRenderer;

    // Telemetry
    public float currentFps = 0f;
    public bool videoConnected = false;

    private Texture2D tex;
    private Thread streamThread;
    private byte[] latestFrame;
    private readonly object frameLock = new object();
    private bool running = true;

    private int frameCounter = 0;
    private float fpsTimer = 0f;

    void Start()
    {
        tex = new Texture2D(2, 2);
        targetRenderer.material.mainTexture = tex;

        streamThread = new Thread(ReadStream);
        streamThread.IsBackground = true;
        streamThread.Start();
    }

    void ReadStream()
    {
        while (running)
        {
            try
            {
                HttpWebRequest request = (HttpWebRequest)WebRequest.Create(streamUrl);
                request.Timeout = 5000;
                request.ReadWriteTimeout = 5000;
                HttpWebResponse response = (HttpWebResponse)request.GetResponse();
                Stream stream = response.GetResponseStream();

                List<byte> buffer = new List<byte>();
                byte[] readBuf = new byte[4096];

                while (running)
                {
                    int bytesRead = stream.Read(readBuf, 0, readBuf.Length);
                    if (bytesRead <= 0) continue;

                    for (int i = 0; i < bytesRead; i++)
                        buffer.Add(readBuf[i]);

                    int start = FindMarker(buffer, 0xFF, 0xD8);
                    if (start == -1) continue;
                    int end = FindMarker(buffer, 0xFF, 0xD9, start + 2);
                    if (end == -1) continue;

                    int frameLength = end + 2 - start;
                    byte[] frame = new byte[frameLength];
                    buffer.CopyTo(start, frame, 0, frameLength);

                    lock (frameLock)
                    {
                        latestFrame = frame;
                    }

                    buffer.RemoveRange(0, end + 2);
                }
            }
            catch (System.Exception e)
            {
                Debug.LogWarning("Stream thread error, retrying in 2s: " + e.Message);
                videoConnected = false;
            }

            if (running)
                Thread.Sleep(2000);
        }
    }

    int FindMarker(List<byte> buffer, byte a, byte b, int startIndex = 0)
    {
        for (int i = startIndex; i < buffer.Count - 1; i++)
        {
            if (buffer[i] == a && buffer[i + 1] == b)
                return i;
        }
        return -1;
    }

    void Update()
    {
        byte[] frameToLoad = null;
        lock (frameLock)
        {
            if (latestFrame != null)
            {
                frameToLoad = latestFrame;
                latestFrame = null;
            }
        }

        if (frameToLoad != null)
        {
            tex.LoadImage(frameToLoad);
            frameCounter++;
        }

        fpsTimer += Time.deltaTime;
        if (fpsTimer >= 1f)
        {
            currentFps = frameCounter / fpsTimer;
            frameCounter = 0;
            fpsTimer = 0f;
            videoConnected = currentFps > 0f;
        }
    }

    void OnDestroy()
    {
        running = false;
        if (streamThread != null && streamThread.IsAlive)
            streamThread.Abort();
    }
}