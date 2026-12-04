using System.Numerics;

namespace vnavmesh.Core.Navigation.Models;

public readonly record struct AvoidanceSphere
(
    Vector3 Center,
    float   Radius
)
{
    public static bool SegmentEntersAvoid
    (
        Vector3 from,
        Vector3 to,
        Vector3 center,
        float   radius
    )
    {
        var   abx   = to.X        - from.X;
        var   abz   = to.Z        - from.Z;
        var   lenSq = (abx * abx) + (abz * abz);
        float t;

        if (lenSq < 1e-6f)
            t = 0;
        else
        {
            t = (((center.X - from.X) * abx) + ((center.Z - from.Z) * abz)) / lenSq;
            t = Math.Clamp(t, 0f, 1f);
        }

        var dx           = from.X + (abx * t) - center.X;
        var dz           = from.Z + (abz * t) - center.Z;
        var fromDx       = from.X             - center.X;
        var fromDz       = from.Z             - center.Z;
        var minAllowedSq = MathF.Min(radius * radius, (fromDx * fromDx) + (fromDz * fromDz));
        return (dx * dx) + (dz * dz) + 1e-3f < minAllowedSq;
    }
}
