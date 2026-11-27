using UnityEngine;

[RequireComponent(typeof(MeshFilter), typeof(MeshRenderer))]
public class CurvedScreen : MonoBehaviour
{
    public float radius = 2f;        // distance from viewer
    public float height = 2.5f;      // vertical size of the screen
    public float arcAngle = 90f;     // how many degrees it wraps around you
    public int segments = 30;        // smoothness of the curve

    void Start()
    {
        GenerateMesh();
    }

    void GenerateMesh()
    {
        Mesh mesh = new Mesh();
        int vertCount = (segments + 1) * 2;
        Vector3[] vertices = new Vector3[vertCount];
        Vector2[] uv = new Vector2[vertCount];
        int[] triangles = new int[segments * 6];

        float startAngle = -arcAngle / 2f;
        float angleStep = arcAngle / segments;

        for (int i = 0; i <= segments; i++)
        {
            float angle = (startAngle + angleStep * i) * Mathf.Deg2Rad;
            float x = Mathf.Sin(angle) * radius;
            float z = Mathf.Cos(angle) * radius;

            vertices[i * 2] = new Vector3(x, -height / 2f, z);
            vertices[i * 2 + 1] = new Vector3(x, height / 2f, z);

            float u = (float)i / segments;
            uv[i * 2] = new Vector2(u, 0);
            uv[i * 2 + 1] = new Vector2(u, 1);
        }

        int t = 0;
        for (int i = 0; i < segments; i++)
        {
            int a = i * 2;
            int b = i * 2 + 1;
            int c = (i + 1) * 2;
            int d = (i + 1) * 2 + 1;

            // Two triangles per segment, wound to face inward (toward viewer)
            triangles[t++] = a;
            triangles[t++] = c;
            triangles[t++] = b;

            triangles[t++] = b;
            triangles[t++] = c;
            triangles[t++] = d;
        }

        mesh.vertices = vertices;
        mesh.uv = uv;
        mesh.triangles = triangles;
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();

        GetComponent<MeshFilter>().mesh = mesh;
    }
}