// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SurfaceBinding and the owning-face query in fillet_executive/session/insertion/geometry.rs
// and insertion/geometry/{query,topology_objects}.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The three B-reps available to a blend insertion.</summary>
public enum BrepInsertionBody
{
    /// <summary>The body being blended.</summary>
    Target,
    /// <summary>The construction B-rep holding rails and corners.</summary>
    Pseudo,
    /// <summary>The body holding the constructed blend faces.</summary>
    Intermediate,
}

/// <summary>A reference to a particular face surface in its insertion role and identity domain.</summary>
public sealed class BrepInsertionFace
{
    internal BrepInsertionFace(KernelGeometryContext context, BrepInsertionBody role, Brep body,
        BrepFaceId face, BSplineSurface surface)
    {
        Context = context;
        Role = role;
        Body = body;
        Face = face;
        Surface = surface;
    }

    internal KernelGeometryContext Context { get; }
    internal BSplineSurface Surface { get; }

    /// <summary>The role in which the face was captured.</summary>
    public BrepInsertionBody Role { get; }

    /// <summary>The actual snapshot owning the face.</summary>
    public Brep Body { get; }

    /// <summary>The local slot of the face in that snapshot.</summary>
    public BrepFaceId Face { get; }
}

/// <summary>The target, pseudo and intermediate geometry used by one blend insertion.</summary>
public sealed partial class BrepBlendInsertion
{
    private readonly KernelGeometryContext _context;
    private readonly Brep _target;
    private readonly Brep _pseudo;
    private readonly Brep _intermediate;

    /// <summary>Opens a geometry view and a store for the operation's temporary spline curves.</summary>
    public BrepBlendInsertion(KernelGeometryContext context, Brep target, Brep pseudo, Brep intermediate)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _target = target ?? throw new ArgumentNullException(nameof(target));
        _pseudo = pseudo ?? throw new ArgumentNullException(nameof(pseudo));
        _intermediate = intermediate ?? throw new ArgumentNullException(nameof(intermediate));
        Curves = new(context);
    }

    /// <summary>The temporary curves owned by this operation.</summary>
    public BrepInsertionCurves Curves { get; }

    /// <summary>Captures the actual surface in the given face slot.</summary>
    public BrepInsertionFace BindFace(BrepInsertionBody role, BrepFaceId face)
    {
        var body = Body(role);
        if ((uint)face.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        return new(_context, role, body, face, body.GetFace(face).Surface);
    }

    /// <summary>Resolves the surface's owner and checks that this role still exposes the captured face geometry.</summary>
    /// <exception cref="ArgumentException">The binding belongs to a different context, snapshot or surface.</exception>
    public BrepFace ResolveFace(BrepInsertionFace binding)
    {
        ArgumentNullException.ThrowIfNull(binding);
        var body = Body(binding.Role);
        if (!ReferenceEquals(binding.Context, _context) || !ReferenceEquals(binding.Body, body))
            throw new ArgumentException("The surface binding belongs to a different context or insertion body.", nameof(binding));
        var face = body.GetFace(binding.Face);
        if (!ReferenceEquals(face.Surface, binding.Surface))
            throw new ArgumentException("The surface captured for insertion has been replaced.", nameof(binding));
        return face;
    }

    /// <summary>Classifies the live curve on the bound face. All reported boundary entities belong to its owning body.</summary>
    public bool TryClassifyCurve(BrepInsertionFace face, BrepInsertionCurve curve,
        [NotNullWhen(true)] out BrepFaceCurveClassification? classification, ParameterInterval? interval = null,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ResolveFace(face);
        var retained = Curves.Get(curve);
        return face.Body.TryClassifyFaceCurve(face.Face, retained, interval ?? new(retained.DomainStart, retained.DomainEnd),
            out classification, tolerance, cancellationToken);
    }

    private Brep Body(BrepInsertionBody role) => role switch
    {
        BrepInsertionBody.Target => _target,
        BrepInsertionBody.Pseudo => _pseudo,
        BrepInsertionBody.Intermediate => _intermediate,
        _ => throw new ArgumentOutOfRangeException(nameof(role)),
    };
}
