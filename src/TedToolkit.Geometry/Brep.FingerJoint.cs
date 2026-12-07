namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Infers the thickness axis of a plate from opposite outward planar face areas.</summary>
    /// <param name="cancellationToken">Cancels the face measurements.</param>
    /// <returns>The unique unit direction, or null for non-solid bodies and ambiguous axes.</returns>
    public Vector3d? GetFingerJointPlateAxis(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid)
            return null;
        var samples = new List<FingerJointFaceSample>();
        for (var i = 0; i < Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryReadPlatePlane(i, out var plane))
                samples.Add(new(plane.Normal, GetFaceArea(new(i))));
        }
        return FingerJointGeometry.GetPlateAxis(samples.ToArray());
    }
}
