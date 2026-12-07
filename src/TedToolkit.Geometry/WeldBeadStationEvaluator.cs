// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the paired station evaluation in SolidCore's blend/foot_blend.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A section station on a weld joint with both support toes.</summary>
/// <param name="Parameter">The parameter of the station along the joint.</param>
/// <param name="Root">The point on the joint where the weld legs meet.</param>
/// <param name="Tangent">The unit tangent along the joint.</param>
/// <param name="First">The toe on the first support.</param>
/// <param name="Second">The toe on the second support.</param>
public readonly record struct WeldBeadStation(double Parameter, Point3d Root, Vector3d Tangent, WeldBeadFoot First, WeldBeadFoot Second);

/// <summary>A failed weld station and its toe refusal when a support was reached.</summary>
/// <param name="Reason">The failed stage.</param>
/// <param name="ToeRefusal">The reason the selected support refused its toe.</param>
public readonly record struct WeldBeadStationFailure(WeldBeadStationRefusal Reason, WeldBeadFootRefusal ToeRefusal = default);

/// <summary>The stage that refused a weld section station.</summary>
public enum WeldBeadStationRefusal
{
    /// <summary>The station was found.</summary>
    None,
    /// <summary>The parameter, point or tangent of the joint is invalid.</summary>
    Leader,
    /// <summary>The first support refused its toe.</summary>
    FirstSupport,
    /// <summary>The second support refused its toe.</summary>
    SecondSupport,
    /// <summary>The transverse section is invalid or cannot be represented.</summary>
    Section,
    /// <summary>The fitted span is invalid or did not reach the requested sample tolerance.</summary>
    Fit,
    /// <summary>The shaped ends do not fit inside the span or its length cannot be measured.</summary>
    EndZones,
    /// <summary>A trim or end cap could not be constructed from the weld boundary.</summary>
    Boundary,
    /// <summary>The section, support strips and caps could not be sewn into a solid.</summary>
    Stitch,
}

/// <summary>Evaluates weld section stations between two oriented supports along a joint curve.</summary>
public sealed partial class WeldBeadStationEvaluator
{
    private readonly ICurve3d _leader;
    private readonly WeldBeadFootSolver _first;
    private readonly WeldBeadFootSolver _second;

    /// <summary>Prepares the joint curve and its two oriented support solvers.</summary>
    /// <param name="leader">The curve on both supports along which the root runs.</param>
    /// <param name="first">The support receiving the first leg.</param>
    /// <param name="second">The support receiving the second leg.</param>
    /// <exception cref="ArgumentNullException">An input is null.</exception>
    public WeldBeadStationEvaluator(ICurve3d leader, WeldBeadFootSolver first, WeldBeadFootSolver second)
    {
        ArgumentNullException.ThrowIfNull(leader);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        _leader = leader;
        _first = first;
        _second = second;
    }

    /// <summary>Evaluates the root, tangent and both support toes at a joint parameter.</summary>
    /// <param name="parameter">A finite parameter in the joint's domain.</param>
    /// <param name="firstLeg">The distance from the root to the toe on the first support.</param>
    /// <param name="secondLeg">The distance from the root to the toe on the second support.</param>
    /// <param name="station">The station on success.</param>
    /// <param name="failure">The failed stage and support refusal.</param>
    /// <param name="previous">An adjacent completed station, used for the support retries.</param>
    /// <param name="rootTolerance">The finite nonnegative distance allowed between the joint and its supports.</param>
    /// <returns>True when both toes are found in the same transverse plane.</returns>
    public bool TryEvaluate(double parameter, double firstLeg, double secondLeg, out WeldBeadStation station,
        out WeldBeadStationFailure failure, WeldBeadStation? previous = null, double rootTolerance = Brep.DefaultTolerance)
    {
        station = default;
        failure = new(WeldBeadStationRefusal.Leader);
        if (!TryReadLeader(parameter, out var root, out var tangent))
            return false;
        if (!_first.TryFindFoot(root, tangent, firstLeg, out var first, out var toeRefusal, previous?.First, rootTolerance))
        {
            failure = new(WeldBeadStationRefusal.FirstSupport, toeRefusal);
            return false;
        }
        if (!_second.TryFindFoot(root, tangent, secondLeg, out var second, out toeRefusal, previous?.Second, rootTolerance))
        {
            failure = new(WeldBeadStationRefusal.SecondSupport, toeRefusal);
            return false;
        }
        station = new(parameter, root, tangent, first, second);
        failure = default;
        return true;
    }

    private bool TryReadLeader(double parameter, out Point3d root, out Vector3d tangent)
    {
        root = default;
        tangent = default;
        if (!double.IsFinite(parameter) || parameter < _leader.DomainStart || parameter > _leader.DomainEnd)
            return false;
        var jet = _leader.EvaluateJet(parameter, SplineKnotSide.Right);
        root = jet.Position;
        return root.IsFinite && jet.FirstDerivative.TryUnitize(out tangent);
    }
}
