// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SM_AI_MASS_PROPERTIES and the corresponding volume contributions in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Stores a density and effective thickness on a B-rep face.</summary>
/// <param name="Density">The finite density stored on the face.</param>
/// <param name="Thickness">The finite thickness in model units. Sheet volume uses thickness above 1e-12.</param>
public readonly record struct BrepFaceMassAttribute(double Density, double Thickness);

/// <summary>Stores a density and effective cross-section radius on a B-rep edge.</summary>
/// <param name="Density">The finite density stored on the edge.</param>
/// <param name="Radius">The finite radius in model units. Wire volume uses its square.</param>
public readonly record struct BrepEdgeMassAttribute(double Density, double Radius);

/// <summary>Stores a density and effective sphere radius on a B-rep vertex.</summary>
/// <param name="Density">The finite density stored on the vertex.</param>
/// <param name="Radius">The finite radius in model units. Isolated vertex volume uses its signed cube.</param>
public readonly record struct BrepVertexMassAttribute(double Density, double Radius);

public sealed partial class Brep
{
    /// <summary>Creates a snapshot with a face mass attribute replaced or removed.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="attribute">The new attribute, or null to remove it.</param>
    /// <returns>A snapshot with the same topology IDs and the requested attribute state.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid or an attribute component is nonfinite.</exception>
    public Brep WithFaceMassAttribute(BrepFaceId face, BrepFaceMassAttribute? attribute)
    {
        var entity = RequireFaceForQuery(face);
        if (attribute is { } value)
            ValidateMassAttribute(value.Density, value.Thickness, nameof(attribute));
        var faces = (BrepFace[])_faces.Clone();
        faces[face.Index] = entity.WithMassAttribute(attribute);
        return new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    /// <summary>Creates a snapshot with an edge mass attribute replaced or removed.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="attribute">The new attribute, or null to remove it.</param>
    /// <returns>A snapshot with the same topology IDs and the requested attribute state.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is invalid or an attribute component is nonfinite.</exception>
    public Brep WithEdgeMassAttribute(BrepEdgeId edge, BrepEdgeMassAttribute? attribute)
    {
        var entity = RequireEdgeForQuery(edge);
        if (attribute is { } value)
            ValidateMassAttribute(value.Density, value.Radius, nameof(attribute));
        var edges = (BrepEdge[])_edges.Clone();
        edges[edge.Index] = entity with { MassAttribute = attribute };
        return new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    /// <summary>Creates a snapshot with a vertex mass attribute replaced or removed.</summary>
    /// <param name="vertex">The vertex ID in this snapshot.</param>
    /// <param name="attribute">The new attribute, or null to remove it.</param>
    /// <returns>A snapshot with the same topology IDs and the requested attribute state.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID is invalid or an attribute component is nonfinite.</exception>
    public Brep WithVertexMassAttribute(BrepVertexId vertex, BrepVertexMassAttribute? attribute)
    {
        if ((uint)vertex.Index >= _vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if (attribute is { } value)
            ValidateMassAttribute(value.Density, value.Radius, nameof(attribute));
        var vertices = (BrepVertex[])_vertices.Clone();
        vertices[vertex.Index] = vertices[vertex.Index] with { MassAttribute = attribute };
        return new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private bool HasMassAttributes() => _faces.Any(face => face.MassAttribute.HasValue) ||
        _edges.Any(edge => edge.MassAttribute.HasValue) || _vertices.Any(vertex => vertex.MassAttribute.HasValue);

    private static void ValidateMassAttribute(double density, double dimension, string parameterName)
    {
        if (!(double.IsFinite(density) && double.IsFinite(dimension)))
            throw new ArgumentOutOfRangeException(parameterName, "Mass attribute components must be finite.");
    }

    private ScaledNumber SumAttributeVolumes(double relativeTolerance)
    {
        ScaledNumber volume = default;
        if (_faces.Any(face => face.MassAttribute is { Thickness: > MinimumMassPropertyMeasure }))
        {
            var regions = new BrepRegionId?[_faces.Length];
            var separating = new bool[_faces.Length];
            foreach (var shell in _shells)
                foreach (var use in shell.Faces)
                {
                    var index = use.Face.Index;
                    regions[index] ??= shell.Region;
                    separating[index] |= regions[index] != shell.Region;
                }

            for (var i = 0; i < _faces.Length; i++)
                if (regions[i].HasValue && !separating[i] &&
                    _faces[i].MassAttribute is { Thickness: > MinimumMassPropertyMeasure } attribute)
                {
                    var face = _faces[i];
                    volume = volume.Add(MeasureSheetThicknessVolume(face, attribute.Thickness, relativeTolerance));
                }
        }

        if (_edges.Any(edge => edge.MassAttribute is { Radius: not 0 }))
        {
            var visited = new HashSet<BrepEdgeId>();
            foreach (var shell in _shells)
                foreach (var id in shell.WireEdges)
                {
                    var edge = GetEdge(id);
                    if (edge.MassAttribute is not { Radius: not 0 } attribute || !visited.Add(id))
                        continue;
                    var radius = ScaledNumber.From(attribute.Radius);
                    var estimate = CurveLength.MeasureChords(edge.Interval, 10, edge.Curve.Evaluate, SplineKnotSide.Left);
                    var accuracy = estimate > 0 ? relativeTolerance * estimate : relativeTolerance;
                    var length = BrepCurveGeometry.GetLength(edge, Math.Max(double.Epsilon, accuracy));
                    volume = volume.Add(radius.Multiply(radius).Multiply(ScaledNumber.From(length)).Multiply(ScaledNumber.From(Math.PI)));
                }
        }

        if (_vertices.Any(vertex => vertex.MassAttribute is { Radius: not 0 }))
        {
            var attached = ReadAttachedVertices();
            for (var i = 0; i < _vertices.Length; i++)
                if (!attached[i] && _vertices[i].MassAttribute is { Radius: not 0 } attribute)
                {
                    var radius = ScaledNumber.From(attribute.Radius);
                    volume = volume.Add(radius.Multiply(radius).Multiply(radius).Multiply(ScaledNumber.From(4 * Math.PI / 3)));
                }
        }
        return volume;
    }

    private ScaledNumber MeasureSheetThicknessVolume(BrepFace face, double thickness, double relativeTolerance)
    {
        var depth = ScaledNumber.From(thickness);
        if (face.SurfaceLabel is SphereFaceLabel sphere && sphere.Radius > 0 && double.IsFinite(sphere.Radius) &&
            face.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
        {
            // The offsets of a sphere are concentric. Averaging their squared radius ratios
            // gives the same offset area integral without evaluating a singular normal at a pole.
            var ratio = depth.Divide(ScaledNumber.From(sphere.Radius)).Multiply(ScaledNumber.From(.5));
            var scale = ScaledNumber.From(1).Add(ratio.Multiply(ratio));
            var area = new FaceIntegration(this, face, relativeTolerance, FaceIntegral.Area).MeasureScaledArea();
            return area.Multiply(scale).Multiply(depth);
        }

        var offset = new FaceIntegration(this, face, relativeTolerance, FaceIntegral.OffsetArea, halfThickness: thickness / 2);
        return offset.MeasureScaledArea().Multiply(depth);
    }
}
