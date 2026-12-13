// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the operation-owned curve slots in blend/fillet_executive/session/insertion/curves.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies an operation-owned spline in the store that retained it.</summary>
public sealed class BrepInsertionCurve
{
    internal BrepInsertionCurve(KernelObjectReference identity) => Identity = identity;

    /// <summary>The type and key supplied to the issuing context's notification observers.</summary>
    public KernelObjectReference Identity { get; }
}

/// <summary>Owns exact independent spline copies for the lifetime of a fillet insertion.</summary>
public sealed class BrepInsertionCurves
{
    private readonly KernelGeometryContext _context;
    private readonly Dictionary<BrepInsertionCurve, BSplineCurve> _live = [];
    private readonly HashSet<BrepInsertionCurve> _destroying = [];

    /// <summary>Creates an empty curve store in the supplied geometry notification domain.</summary>
    public BrepInsertionCurves(KernelGeometryContext context)
    {
        ArgumentNullException.ThrowIfNull(context);
        _context = context;
    }

    /// <summary>Retains a copy of the complete control net and issues a fresh identity in this context.</summary>
    public BrepInsertionCurve Retain(BSplineCurve source)
    {
        ArgumentNullException.ThrowIfNull(source);
        var copy = BSplineCurve.FromControlNet(source.Degree, source.ControlPoints, source.Knots, source.Weights);
        var binding = new BrepInsertionCurve(_context.IssueInsertionSplineIdentity());
        lock (_live) _live.Add(binding, copy);
        return binding;
    }

    /// <summary>Resolves a live binding to the retained spline, including after subsequent insertions.</summary>
    /// <exception cref="ArgumentException">The binding belongs to a different store or was destroyed.</exception>
    public BSplineCurve Get(BrepInsertionCurve binding)
    {
        ArgumentNullException.ThrowIfNull(binding);
        lock (_live)
            return _live.TryGetValue(binding, out var curve) ? curve : throw UnknownBinding();
    }

    /// <summary>Notifies the context and then retires the spline. Observers may read the curve during notification.
    /// If an observer throws, the curve remains available and destruction may be retried.</summary>
    /// <exception cref="ArgumentException">The binding belongs to another store, was destroyed, or is undergoing destruction.</exception>
    public void Destroy(BrepInsertionCurve binding)
    {
        ArgumentNullException.ThrowIfNull(binding);
        lock (_live)
            if (!_live.ContainsKey(binding) || !_destroying.Add(binding))
                throw UnknownBinding();
        try
        {
            KernelObjectNotifications.Notify(_context, KernelNotifyOperation.Destruction, binding.Identity);
        }
        catch
        {
            lock (_live) _destroying.Remove(binding);
            throw;
        }
        lock (_live)
        {
            _live.Remove(binding);
            _destroying.Remove(binding);
        }
    }

    private static ArgumentException UnknownBinding() => new("The curve binding is unavailable for this operation in this store.", "binding");
}

public sealed partial class KernelGeometryContext
{
    private readonly object _insertionSplineIssueLock = new();
    private ulong _insertionSplinesIssued;

    internal KernelObjectReference IssueInsertionSplineIdentity()
    {
        // geom/context.rs reserves the top two bits for geometry and starts issuance at one.
        const ulong geometryKeyBase = 3UL << 62;
        lock (_insertionSplineIssueLock)
        {
            if (_insertionSplinesIssued == ~geometryKeyBase)
                throw new InvalidOperationException("The context's geometry identities have been exhausted.");
            return new(14033, geometryKeyBase | ++_insertionSplinesIssued);
        }
    }
}
