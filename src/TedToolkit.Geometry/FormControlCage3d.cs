// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_cage.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>One directed edge indexing the controls of a form cage.</summary>
/// <param name="Start">The source control index.</param>
/// <param name="End">The destination control index.</param>
public readonly record struct CageEdge(int Start, int End)
{
    internal (int Start, int End) Key => Start < End ? (Start, End) : (End, Start);
}

/// <summary>A consistently oriented quadrilateral indexing the controls of a form cage.</summary>
/// <param name="A">The first corner.</param>
/// <param name="B">The second corner.</param>
/// <param name="C">The third corner.</param>
/// <param name="D">The fourth corner.</param>
public readonly record struct CageQuad(int A, int B, int C, int D)
{
    /// <summary>Gets a control index in the cyclic order of the oriented face.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The local corner is outside the range from zero to three.</exception>
    public int this[int corner] => corner switch
    {
        0 => A,
        1 => B,
        2 => C,
        3 => D,
        _ => throw new ArgumentOutOfRangeException(nameof(corner)),
    };
}

/// <summary>Primitive shapes with a stable oriented quad layout.</summary>
public enum FormCagePrimitive
{
    /// <summary>A rectangular box.</summary>
    Box,
    /// <summary>An open grid in the XY plane.</summary>
    Plane,
    /// <summary>A cube grid mapped to a spherical control cage.</summary>
    Quadball,
    /// <summary>A cylinder with quadrilateral caps.</summary>
    Cylinder,
    /// <summary>A latitude-longitude sphere with quadrilateral poles.</summary>
    Sphere,
    /// <summary>A periodic torus.</summary>
    Torus,
    /// <summary>A hollow tube with annular caps.</summary>
    Tube,
    /// <summary>A capped pipe following an open path.</summary>
    Pipe,
}

/// <summary>The authored dimensions and sampling counts of a primitive cage.</summary>
/// <param name="Dimensions">The positive width, depth, and height. Circular families use half the width when radii are implicit.</param>
/// <param name="Segments">The three sampling counts. Circular families use X around and Y along the sweep or meridian.</param>
/// <param name="OuterRadius">The outside tube radius or the major torus radius.</param>
/// <param name="InnerRadius">The inside tube radius or the minor torus radius.</param>
public readonly record struct FormCageOptions(Vector3d Dimensions, (int X, int Y, int Z) Segments,
    double OuterRadius = 0, double InnerRadius = 0);

/// <summary>An immutable collection of spatial controls and indexed oriented quads for subdivision editing.</summary>
public sealed partial class FormControlCage3d
{
    /// <summary>The maximum number of editable controls.</summary>
    public const int MaximumControls = 40_000;
    /// <summary>The maximum number of editable faces.</summary>
    public const int MaximumFaces = 30_000;
    /// <summary>The maximum number of authored pipe path points.</summary>
    public const int MaximumPathPoints = 128;

    private const double MaximumEditableCoordinate = 100_000;
    private const double MinimumDirectionLength = 1e-9;
    private readonly Point3d[] _controls;
    private readonly CageQuad[] _faces;

    /// <summary>Copies finite controls and quad cycles in the supplied index order.</summary>
    /// <param name="controls">The control coordinates.</param>
    /// <param name="faces">Quad faces indexing the supplied controls.</param>
    /// <exception cref="ArgumentException">The inputs exceed the cage budget, contain a nonfinite control, or contain an invalid index.</exception>
    public FormControlCage3d(ReadOnlySpan<Point3d> controls, ReadOnlySpan<CageQuad> faces)
    {
        if (controls.Length > MaximumControls || faces.Length > MaximumFaces)
            throw new ArgumentException("The geometry exceeds the editable cage budget.");
        foreach (var point in controls)
            if (!point.IsFinite)
                throw new ArgumentException("Cage controls must be finite.", nameof(controls));
        foreach (var face in faces)
            for (var corner = 0; corner < 4; corner++)
                if ((uint)face[corner] >= (uint)controls.Length)
                    throw new ArgumentException("A cage face references an undefined control.", nameof(faces));
        _controls = controls.ToArray();
        _faces = faces.ToArray();
    }

    private FormControlCage3d(Point3d[] controls, CageQuad[] faces)
    {
        _controls = controls;
        _faces = faces;
    }

    /// <summary>Gets the controls in their stable index order.</summary>
    public ReadOnlySpan<Point3d> Controls => _controls;

    /// <summary>Gets the oriented faces in their stable index order.</summary>
    public ReadOnlySpan<CageQuad> Faces => _faces;

    /// <summary>Checks numeric dimensions, segment counts, radii, and optional path coordinates.</summary>
    /// <remarks>Dimensions range from 0.1 to 10,000, segment counts from 1 to 16, and radii from zero to 10,000.
    /// The optional path has at most 128 points within 100,000 units of the origin.</remarks>
    public static bool IsValidPrimitiveMetadata(FormCageOptions options, ReadOnlySpan<Point3d> path = default)
    {
        var (x, y, z) = options.Dimensions;
        var (nx, ny, nz) = options.Segments;
        if (x is not (>= .1 and <= 10_000) || y is not (>= .1 and <= 10_000) || z is not (>= .1 and <= 10_000) ||
            nx is not (>= 1 and <= 16) || ny is not (>= 1 and <= 16) || nz is not (>= 1 and <= 16) ||
            options.OuterRadius is not (>= 0 and <= 10_000) || options.InnerRadius is not (>= 0 and <= 10_000) ||
            path.Length > MaximumPathPoints)
            return false;
        foreach (var point in path)
            if (!(point.OffsetFrom(default).Length <= MaximumEditableCoordinate))
                return false;
        return true;
    }

    /// <summary>Constructs a primitive with stable control and quad indices.</summary>
    /// <param name="primitive">The required primitive family.</param>
    /// <param name="options">Dimensions, radii, and subdivision counts.</param>
    /// <param name="cage">The generated cage on success.</param>
    /// <param name="path">The optional open path for a pipe. Empty uses a three-point path derived from the height.</param>
    public static bool TryCreatePrimitive(FormCagePrimitive primitive, FormCageOptions options,
        [NotNullWhen(true)] out FormControlCage3d? cage, ReadOnlySpan<Point3d> path = default)
    {
        cage = null;
        if (!IsValidPrimitiveMetadata(options, path))
            return false;
        var (around, along, _) = options.Segments;
        var radius = options.Dimensions.X / 2;
        var height = options.Dimensions.Z;
        var (outer, inner) = (options.OuterRadius, options.InnerRadius);
        cage = primitive switch
        {
            FormCagePrimitive.Box => BuildGrid(options.Dimensions, options.Segments, false),
            FormCagePrimitive.Plane => BuildGrid(options.Dimensions, options.Segments, true),
            FormCagePrimitive.Quadball => BuildQuadball(radius, around),
            FormCagePrimitive.Cylinder => BuildCylinder(radius, height, around, along),
            FormCagePrimitive.Sphere => BuildSphere(radius, around, along),
            FormCagePrimitive.Torus when inner > 0 && outer > inner && outer + inner <= 10_000 =>
                BuildTorus(outer, inner, around, along),
            FormCagePrimitive.Tube when inner > 0 && outer > inner => BuildTube(outer, inner, height, around, along),
            FormCagePrimitive.Pipe => BuildPipe(radius, height, around, along, path),
            _ => null,
        };
        return cage is not null;
    }

    /// <summary>Projects a cube grid radially while retaining its control and quad ordering.</summary>
    /// <param name="size">The diameter from 0.1 through 10,000 units.</param>
    /// <param name="segments">The subdivision count per axis, from one through four.</param>
    /// <param name="cage">The radially projected cage on success.</param>
    public static bool TryCreateRadialBox(double size, int segments, [NotNullWhen(true)] out FormControlCage3d? cage)
    {
        cage = null;
        if (size is not (>= .1 and <= 10_000) || segments is not (>= 1 and <= 4))
            return false;
        var result = BuildGrid(new(size, size, size), (segments, segments, segments), false);
        for (var i = 0; i < result._controls.Length; i++)
        {
            result._controls[i].OffsetFrom(default).TryNormalizeDirection(out var unit);
            result._controls[i] = unit.Scale(size / 2).AsPoint();
        }
        cage = result;
        return true;
    }

    private static bool TryCageDirection(Vector3d vector, out Vector3d unit) =>
        vector.TryGetLengthAndDirection(out var length, out unit) && double.IsFinite(length) && length > MinimumDirectionLength;

    private static bool IsEditablePoint(Point3d point) => point.IsFinite && point.MaximumMagnitude <= MaximumEditableCoordinate;
}
