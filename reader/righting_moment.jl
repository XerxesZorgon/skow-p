# Righting moment of the 39 ft plywood scow. Study only, not for construction.
# Needs scow_sections.csv in the same folder. No packages. Run: julia righting_moment.jl
using DelimitedFiles

const RHO = 1025.0          # sea water, kg/m^3
const G   = 9.81            # gravity, m/s^2
MASS = 10_900.0             # boat plus 381 kg of water in the keel cases, kg
KG   = 1.038                # height of the center of gravity above the lowest point of the hull, m

table = readdlm(joinpath(@__DIR__, "scow_sections.csv"), ',', Float64; skipstart = 1)
x = table[:, 1]             # distance from the bow, m

# One closed outline per slice: up the starboard side, down the port side
mirror(p) = [p; [(-y, z) for (y, z) in reverse(p)]]
hull(r)  = mirror([(0.0, r[2]), (r[3], r[4]), (r[5], r[6]), (r[7], r[8])])
cabin(r) = mirror([(r[9], r[10]), (r[11], r[12])])
slices = [(hull(r), cabin(r)) for r in eachrow(table)]

"Area under the water surface z = h of one outline heeled by phi, and that area times its sideways center."
function immersed(outline, h, phi)
    c, s = cos(phi), sin(phi)
    q = [(y*c + z*s, -y*s + z*c - h) for (y, z) in outline]      # turn the boat, not the sea
    wet = Tuple{Float64,Float64}[]
    for i in eachindex(q)                                        # keep only what lies below the surface
        a, b = q[i], q[mod1(i + 1, length(q))]
        a[2] <= 0 && push!(wet, a)
        if a[2] * b[2] < 0
            t = a[2] / (a[2] - b[2]); push!(wet, (a[1] + t*(b[1] - a[1]), 0.0))
        end
    end
    A = M = 0.0
    for i in eachindex(wet)
        a, b = wet[i], wet[mod1(i + 1, length(wet))]
        w = a[1]*b[2] - b[1]*a[2]; A += w/2; M += w*(a[1] + b[1])/6
    end
    return A < 0 ? (-A, -M) : (A, M)
end

trapz(x, f) = sum((x[i+1] - x[i]) * (f[i+1] + f[i]) / 2 for i in 1:length(x)-1)

"Volume under water, and volume times its sideways center."
function underwater(h, phi)
    parts = [immersed(a, h, phi) .+ immersed(b, h, phi) for (a, b) in slices]
    return trapz(x, first.(parts)), trapz(x, last.(parts))
end

"Raise or lower the sea until the boat displaces its own weight."
function waterline(phi)
    lo, hi = -5.0, 5.0
    for _ in 1:60
        mid = (lo + hi)/2
        underwater(mid, phi)[1] * RHO < MASS ? (lo = mid) : (hi = mid)
    end
    return (lo + hi)/2
end

function righting_moment(deg)
    phi = deg2rad(deg); V, M = underwater(waterline(phi), phi)
    GZ = M/V - KG*sin(phi)                                       # righting arm, m
    return MASS * G * GZ / 1000                                  # kNm
end

println("Volume at 0.585 m draft: ", round(underwater(0.585, 0.0)[1]; digits = 3), " m^3 (FREE!ship: 9.026)")
println("Heel (deg)  Righting moment (kNm)")
for d in (5, 10, 18, 30, 45, 60, 75, 90, 105, 120)
    println(lpad(d, 6), lpad(round(righting_moment(d); digits = 1), 16))
end
function vanishing()                                             # heel at which the moment falls to zero
    lo, hi = 60.0, 150.0
    for _ in 1:40
        mid = (lo + hi)/2; righting_moment(mid) > 0 ? (lo = mid) : (hi = mid)
    end
    return lo
end
println("The boat rights itself from up to ", round(vanishing(); digits = 1), " degrees")
