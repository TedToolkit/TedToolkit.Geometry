// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>The first proven material encountered by a finite scene ray.</summary>
public enum BrepRaySceneOutcome
{
    /// <summary>The scene has no material hit in the requested depth range.</summary>
    Miss,
    /// <summary>The first proven material belongs to an edited owner.</summary>
    Hit,
    /// <summary>The first proven material belongs to an edited face without an owner.</summary>
    Foreign,
    /// <summary>The first proven material belongs to an opaque context record.</summary>
    Occluded,
    /// <summary>A possible hit prevents a certified first-material answer.</summary>
    Unresolved,
}

/// <summary>A failure to prepare a scene or finish a ray proof.</summary>
public enum BrepRaySceneError
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>The owner map has a different length from the edited face table.</summary>
    InvalidOwnerMap,
    /// <summary>The scene exceeds the face or context limit.</summary>
    GeometryBudget,
    /// <summary>The input ray or depth range is invalid.</summary>
    InvalidRay,
    /// <summary>The supplied work budget is exhausted.</summary>
    ProofWorkExhausted,
    /// <summary>The proof could not allocate its working storage.</summary>
    ProofAllocation,
    /// <summary>The face proof could not form a valid ray.</summary>
    ProofInvalidRay,
}

/// <summary>The first-material outcome of a scene ray.</summary>
/// <typeparam name="TOwner">The value identity used to group edited faces.</typeparam>
/// <param name="Outcome">The certified outcome.</param>
/// <param name="Owner">The edited owner when the outcome is a hit.</param>
/// <param name="Depth">The closed ray-parameter enclosure for an owned, foreign, or occluding hit.</param>
public readonly record struct BrepRaySceneResult<TOwner>(BrepRaySceneOutcome Outcome,
    TOwner? Owner = null, BrepRaySceneInterval? Depth = null) where TOwner : struct;

/// <summary>Certifies the first material met by a bounded ray in an edited B-rep and its opaque context.</summary>
/// <typeparam name="TOwner">The value identity used to group edited faces.</typeparam>
/// <remarks>
/// Planes and polynomial or rational tensor charts with qualified spline trims can certify hits.
/// The scene uses interval knot insertion within the modeled domain. A gap between neighboring trims
/// needs a certified lift at their shared vertex. Qualified spline bounds
/// still apply when a face cannot be proved. Such a face remains a possible blocker within its depth band.
/// A prepared scene retains immutable records and can serve concurrent rays with independent work counters.
/// </remarks>
public sealed class BrepRayScene<TOwner> where TOwner : struct
{
    /// <summary>The largest number of edited and context faces in one scene.</summary>
    public const int MaximumFaces = BrepRaySceneArbitration<TOwner>.MaximumFaces;

    /// <summary>The largest number of opaque context records in one scene.</summary>
    public const int MaximumContextRecords = BrepRaySceneArbitration<TOwner>.MaximumContextRecords;

    private static readonly BrepAffineRaySceneFaceSource FaceSource = new();
    private readonly BrepRaySceneArbitration<TOwner> _scene;

    private BrepRayScene(BrepRaySceneArbitration<TOwner> scene) => _scene = scene;

    /// <summary>Prepares the edited faces, native owner identities, and opaque context.</summary>
    /// <param name="edited">The edited B-rep in the scene's world frame.</param>
    /// <param name="owners">One value per edited face in record order. A null value means foreign material.</param>
    /// <param name="context">Opaque records in the same world frame.</param>
    /// <param name="remainingWork">The available work units, reduced as preparation proceeds.</param>
    /// <param name="scene">The reusable scene on success.</param>
    /// <param name="error">The reason preparation stopped.</param>
    /// <returns>True when the scene is available.</returns>
    /// <exception cref="ArgumentNullException">The edited record or an entry in the context is null.</exception>
    public static bool TryPrepare(BrepRecord edited, ReadOnlySpan<TOwner?> owners, ReadOnlySpan<BrepRecord> context,
        ref ulong remainingWork, [NotNullWhen(true)] out BrepRayScene<TOwner>? scene, out BrepRaySceneError error)
    {
        if (!BrepRaySceneArbitration<TOwner>.TryPrepare(edited, owners, context, FaceSource, ref remainingWork,
                out var arbitration, out error))
        {
            scene = null;
            return false;
        }

        scene = new(arbitration);
        return true;
    }

    /// <summary>Certifies the scene's front over the given raw ray-parameter interval.</summary>
    /// <param name="origin">The finite world-space ray origin.</param>
    /// <param name="direction">The finite nonzero world-space direction. Its length sets the parameter scale.</param>
    /// <param name="depthStart">The finite, nonnegative lower parameter.</param>
    /// <param name="depthEnd">The finite upper parameter, strictly greater than the lower parameter.</param>
    /// <param name="remainingWork">The available work units, reduced as the proof proceeds.</param>
    /// <param name="result">The completed scene answer, which may be unresolved.</param>
    /// <param name="error">The reason the proof stopped.</param>
    /// <returns>True when the scene returned an answer.</returns>
    public bool TryFront(Point3d origin, Vector3d direction, double depthStart, double depthEnd, ref ulong remainingWork,
        out BrepRaySceneResult<TOwner> result, out BrepRaySceneError error) =>
        _scene.TryFront(origin, direction, depthStart, depthEnd, ref remainingWork, out result, out error);
}
