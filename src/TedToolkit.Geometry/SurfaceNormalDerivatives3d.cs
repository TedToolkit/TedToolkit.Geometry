namespace TedToolkit.Geometry;

/// <summary>The oriented unit normal and its first and second parameter derivatives.</summary>
/// <param name="Normal">The unit direction of the U tangent crossed with the V tangent.</param>
/// <param name="DerivativeU">The first derivative of the unit normal with respect to U.</param>
/// <param name="DerivativeV">The first derivative of the unit normal with respect to V.</param>
/// <param name="DerivativeUU">The second derivative with respect to U.</param>
/// <param name="DerivativeUV">The mixed U and V derivative.</param>
/// <param name="DerivativeVV">The second derivative with respect to V.</param>
public readonly record struct SurfaceNormalDerivatives3d(
    Vector3d Normal, Vector3d DerivativeU, Vector3d DerivativeV,
    Vector3d DerivativeUU, Vector3d DerivativeUV, Vector3d DerivativeVV);
