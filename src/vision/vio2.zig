//! Dependency-free scalar baseline for Zig 0.16-style language syntax.
//! Images are grayscale, rectified, with explicit row stride. No heap allocation.
//! Caller owns all scratch and outputs; inputs must be finite and dimensions valid.
const std = @import("std");

pub const Image = struct {
    pixels: []const u8,
    width: usize,
    height: usize,
    stride: usize,
    pub fn at(self: Image, x: usize, y: usize) u8 {
        return self.pixels[y * self.stride + x];
    }
    pub fn offset(self: Image, x: usize, y: usize, dx: i32, dy: i32) u8 {
        return self.at(@intCast(@as(isize, @intCast(x)) + dx), @intCast(@as(isize, @intCast(y)) + dy));
    }
};
pub const Keypoint = struct { x: usize, y: usize, score: u8 };
const circle = [16][2]i32{ .{0,-3}, .{1,-3}, .{2,-2}, .{3,-1}, .{3,0}, .{3,1}, .{2,2}, .{1,3}, .{0,3}, .{-1,3}, .{-2,2}, .{-3,1}, .{-3,0}, .{-3,-1}, .{-2,-2}, .{-1,-3} };

pub fn hasArc9(mask: u16) bool {
    const m: u32 = @as(u32, mask) | (@as(u32, mask) << 16);
    const r2 = m & (m >> 1);
    const r4 = r2 & (r2 >> 2);
    const r8 = r4 & (r4 >> 4);
    return (r8 & (m >> 8) & 0xffff) != 0;
}

// Returns zero for rejection; otherwise the largest strict threshold + 1.
// Valid only for pixels at least 3 pixels from all image edges.
pub fn fastScore(img: Image, x: usize, y: usize, threshold: u8) u8 {
    const center: i16 = img.at(x,y);
    const t: i16 = threshold;
    var bright: u8 = 0;
    var dark: u8 = 0;
    inline for (.{0,4,8,12}) |i| {
        const v = @as(i16,img.offset(x,y,circle[i][0],circle[i][1])) - center;
        bright += @intFromBool(v > t);
        dark += @intFromBool(v < -t);
    }
    // A 9-pixel arc contains at least two of the four compass points.
    if (bright < 2 and dark < 2) return 0;
    var hi: u16 = 0;
    var lo: u16 = 0;
    var delta: [16]i16 = undefined;
    for (circle,0..) |p,i| {
        const v = @as(i16,img.offset(x,y,p[0],p[1])) - center;
        delta[i] = v;
        const bit = @as(u16,1) << @as(u4,@intCast(i));
        if (v > t) hi |= bit;
        if (v < -t) lo |= bit;
    }
    if (!hasArc9(hi) and !hasArc9(lo)) return 0;
    var score: i16 = 0;
    for (0..16) |i| {
        var mn: i16 = 255;
        var mx: i16 = -255;
        for (0..9) |j| {
            const v = delta[(i+j)&15];
            mn = @min(mn,v);
            mx = @max(mx,v);
        }
        score = @max(score,@max(mn,-mx));
    }
    return @intCast(score);
}

// NMS plus one best keypoint per cell. scores.len >= width*height;
// cells.len >= ceil(width/cell)*ceil(height/cell). Returns number written.
// Border 16 also permits a circular radius-15 descriptor.
pub fn detect(img: Image, threshold: u8, cell: usize, scores: []u8, cells: []?Keypoint, out: []Keypoint) usize {
    std.debug.assert(cell > 0 and scores.len >= img.width*img.height);
    const cols = (img.width + cell - 1)/cell;
    const rows = (img.height + cell - 1)/cell;
    std.debug.assert(cells.len >= cols*rows);
    @memset(scores[0..img.width*img.height],0);
    @memset(cells[0..cols*rows],null);
    if (img.width < 33 or img.height < 33) return 0;
    for (16..img.height-16) |y| {
        for (16..img.width-16) |x| scores[y*img.width+x] = fastScore(img,x,y,threshold);
    }
    for (16..img.height-16) |y| {
        for (16..img.width-16) |x| {
            const i = y*img.width+x;
            const s = scores[i];
            if (s == 0) continue;
            var keep = true;
            for (y-1..y+2) |yy| {
                for (x-1..x+2) |xx| {
                    const j = yy*img.width+xx;
                    if (scores[j] > s or (scores[j] == s and j < i)) keep = false;
                }
            }
            if (!keep) continue;
            const k = (y/cell)*cols+x/cell;
            if (cells[k]) |old| { if (old.score >= s) continue; }
            cells[k] = .{.x=x,.y=y,.score=s};
        }
    }
    var n: usize = 0;
    for (cells[0..cols*rows]) |maybe| {
        if (maybe) |kp| {
            if (n == out.len) break;
            out[n] = kp; n += 1;
        }
    }
    return n;
}

pub const Descriptor = [4]u64;
pub const Point = [2]i32;
pub const Pair = struct { a: Point, b: Point };
pub const Rng = struct {
    state: u64,
    pub fn next(self: *Rng) u64 {
        self.state +%= 0x9e3779b97f4a7c15;
        var z = self.state;
        z = (z ^ (z >> 30)) *% 0xbf58476d1ce4e5b9;
        z = (z ^ (z >> 27)) *% 0x94d049bb133111eb;
        return z ^ (z >> 31);
    }
    pub fn index(self: *Rng, n: usize) usize { return @intCast(self.next() % @as(u64,@intCast(n))); }
};
fn randomPoint(rng: *Rng) Point {
    while (true) {
        const x = @as(i32,@intCast(rng.index(31)))-15;
        const y = @as(i32,@intCast(rng.index(31)))-15;
        if (x*x+y*y <= 225) return .{x,y};
    }
}
// Fixed random pattern: oriented BRIEF baseline, NOT trained ORB's rBRIEF pattern.
pub fn makePattern() [256]Pair {
    var rng = Rng{.state=42};
    var pattern: [256]Pair = undefined;
    for (&pattern) |*p| {
        const a = randomPoint(&rng);
        var b = randomPoint(&rng);
        while (a[0]==b[0] and a[1]==b[1]) b = randomPoint(&rng);
        p.* = .{.a=a,.b=b};
    }
    return pattern;
}
fn rotate(p: Point, c: f32, s: f32) Point {
    const x: f32 = @floatFromInt(p[0]);
    const y: f32 = @floatFromInt(p[1]);
    return .{ @intFromFloat(@round(c*x-s*y)), @intFromFloat(@round(s*x+c*y)) };
}
pub fn orientation(img: Image, kp: Keypoint) f32 {
    var mx: i32 = 0;
    var my: i32 = 0;
    var y: i32 = -15;
    while (y <= 15) : (y += 1) {
        var x: i32 = -15;
        while (x <= 15) : (x += 1) {
            if (x*x+y*y > 225) continue;
            const v: i32 = img.offset(kp.x,kp.y,x,y);
            mx += x*v; my += y*v;
        }
    }
    return std.math.atan2(@as(f32,@floatFromInt(my)),@as(f32,@floatFromInt(mx)));
}
// Use raw image for orientation, pre-smoothed image for descriptor tests.
pub fn describe(raw: Image, smooth: Image, kp: Keypoint, pattern: *const [256]Pair) Descriptor {
    const theta = orientation(raw,kp);
    const c = @cos(theta); const s = @sin(theta);
    var result: Descriptor = .{0,0,0,0};
    for (pattern,0..) |pair,i| {
        const a = rotate(pair.a,c,s); const b = rotate(pair.b,c,s);
        const bit: u64 = @intFromBool(smooth.offset(kp.x,kp.y,a[0],a[1]) < smooth.offset(kp.x,kp.y,b[0],b[1]));
        result[i/64] |= bit << @as(u6,@intCast(i%64));
    }
    return result;
}
pub fn hamming(a: Descriptor,b: Descriptor) u16 {
    var d: u16 = 0;
    inline for (0..4) |i| d += @popCount(a[i]^b[i]);
    return d;
}
pub const Match = struct { index: usize, distance: u16 };
// pred is a predicted location in current image, radius in pixels.
// Candidate scanning is linear; replace with a grid index after profiling.
pub fn matchOne(query: Descriptor, desc: []const Descriptor, points: []const Keypoint, pred: [2]f32, radius: f32, max_dist: u16) ?Match {
    std.debug.assert(desc.len==points.len);
    var best: u16 = 257; var second: u16 = 257; var index: usize = 0;
    for (desc,points,0..) |d,p,i| {
        const dx = @as(f32,@floatFromInt(p.x))-pred[0];
        const dy = @as(f32,@floatFromInt(p.y))-pred[1];
        if (dx*dx+dy*dy > radius*radius) continue;
        const distance = hamming(query,d);
        if (distance < best) { second=best; best=distance; index=i; }
        else if (distance < second) second=distance;
    }
    if (best > max_dist or best > 256) return null;
    // Ratio test only if a second candidate exists. Use mutual/unique matching too.
    if (second <= 256 and best*5 >= second*4) return null;
    return .{.index=index,.distance=best};
}

pub const Vec3 = @Vector(3,f32);
pub const Intrinsics = struct { fx:f32, fy:f32, cx:f32, cy:f32 };
pub fn unproject(k: Intrinsics, u:f32, v:f32, z:f32) Vec3 {
    return .{(u-k.cx)*z/k.fx,(v-k.cy)*z/k.fy,z};
}
pub const Correspondence = struct { prev:Vec3, curr:Vec3 };
fn dot(a:Vec3,b:Vec3) f32 { return @reduce(.Add,a*b); }
fn cross(a:Vec3,b:Vec3) Vec3 { return .{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
fn unit(v:Vec3) ?Vec3 { const n = @sqrt(dot(v,v)); if (n < 1e-6) return null; return v/@as(Vec3,@splat(n)); }
pub const Pose = struct {
    // Row-major rotation: maps previous camera coordinates to current.
    r:[3]Vec3,
    t:Vec3,
    pub fn rotatePoint(self:Pose,p:Vec3) Vec3 { return .{dot(self.r[0],p),dot(self.r[1],p),dot(self.r[2],p)}; }
    pub fn apply(self:Pose,p:Vec3) Vec3 { return self.rotatePoint(p)+self.t; }
};
fn basis(a:Vec3,b:Vec3,c:Vec3) ?[3]Vec3 {
    const x = unit(b-a) orelse return null;
    const v = unit(c-a) orelse return null;
    const normal = cross(x,v);
    if (dot(normal,normal) < 0.0025) return null;
    const z = unit(normal) orelse return null;
    return .{x,cross(z,x),z};
}
// Cheap 3-point hypothesis, exact for noiseless rigid correspondences.
// Not a least-squares fit for noisy triangles; refine inliers with Horn/Kabsch.
pub fn fit3(a:Correspondence,b:Correspondence,c:Correspondence) ?Pose {
    const u = basis(a.prev,b.prev,c.prev) orelse return null;
    const v = basis(a.curr,b.curr,c.curr) orelse return null;
    var pose = Pose{.r=undefined,.t=@splat(0)};
    for (0..3) |i| pose.r[i] = u[0]*@as(Vec3,@splat(v[0][i])) + u[1]*@as(Vec3,@splat(v[1][i])) + u[2]*@as(Vec3,@splat(v[2][i]));
    const p=(a.prev+b.prev+c.prev)/@as(Vec3,@splat(3));
    const q=(a.curr+b.curr+c.curr)/@as(Vec3,@splat(3));
    pose.t=q-pose.rotatePoint(p);
    return pose;
}
fn residual2(pose:Pose,p:Correspondence) f32 { const e=pose.apply(p.prev)-p.curr; return dot(e,e); }
pub const Consensus = struct { pose:Pose, inliers:usize, iterations:usize, squared_error:f32 };
// Reproducible bounded RANSAC. Score every hypothesis using squared metric error.
// Returns a candidate model; final least-squares refinement is intentionally separate.
pub fn ransac3(pairs:[]const Correspondence, epsilon:f32, max_iterations:usize, min_inliers:usize, seed:u64, mask:[]bool) ?Consensus {
    if (pairs.len < 3 or mask.len < pairs.len or epsilon <= 0) return null;
    @memset(mask[0..pairs.len],false);
    var rng=Rng{.state=seed};
    var best:?Consensus=null;
    const e2=epsilon*epsilon;
    for (0..max_iterations) |iteration| {
        const i=rng.index(pairs.len);
        var j=rng.index(pairs.len-1); if (j>=i) j+=1;
        var k=rng.index(pairs.len-2);
        if (k>=@min(i,j)) k+=1;
        if (k>=@max(i,j)) k+=1;
        const pose=fit3(pairs[i],pairs[j],pairs[k]) orelse continue;
        var n:usize=0; var err:f32=0;
        for (pairs) |p| { const e=residual2(pose,p); if (e<e2) { n+=1; err+=e; } }
        if (best) |old| { if (n<old.inliers or (n==old.inliers and err>=old.squared_error)) continue; }
        best=.{.pose=pose,.inliers=n,.iterations=iteration+1,.squared_error=err};
        if (n==pairs.len) break;
    }
    const result=best orelse return null;
    if (result.inliers<@max(min_inliers,3)) return null;
    for (pairs,mask[0..pairs.len]) |p,*m| m.*=residual2(result.pose,p)<e2;
    return result;
}
// Specialization when IMU supplies a reliable relative rotation: one sample
// determines translation. Refines translation with the mean of inliers.
pub fn ransacKnownRotation(pairs:[]const Correspondence, r:[3]Vec3, epsilon:f32, max_iterations:usize, min_inliers:usize, seed:u64, mask:[]bool) ?Pose {
    if (pairs.len==0 or mask.len<pairs.len or epsilon<=0) return null;
    @memset(mask[0..pairs.len],false);
    var rng=Rng{.state=seed};
    var pose=Pose{.r=r,.t=@splat(0)};
    var best=pose; var count:usize=0;
    const e2=epsilon*epsilon;
    for (0..max_iterations) |_| {
        const p=pairs[rng.index(pairs.len)];
        pose.t=p.curr-pose.rotatePoint(p.prev);
        var n:usize=0;
        for (pairs) |pair| { if (residual2(pose,pair)<e2) n+=1; }
        if (n>count) { count=n; best=pose; }
        if (count==pairs.len) break;
    }
    if (count<@max(min_inliers,1)) return null;
    var sum:Vec3=@splat(0);
    for (pairs) |p| { if (residual2(best,p)<e2) sum+=p.curr-best.rotatePoint(p.prev); }
    best.t=sum/@as(Vec3,@splat(@as(f32,@floatFromInt(count))));
    var n:usize=0;
    for (pairs,mask[0..pairs.len]) |p,*m| { m.*=residual2(best,p)<e2; n+=@intFromBool(m.*); }
    if (n<@max(min_inliers,1)) return null;
    return best;
}

test "FAST arc wrap and rejection" {
    try std.testing.expect(hasArc9(0xf01f));
    try std.testing.expect(!hasArc9(0x00ff));
    try std.testing.expect(!hasArc9(0x5555));
}
test "Hamming 256" { try std.testing.expectEqual(@as(u16,256),hamming(.{0,0,0,0}, .{~@as(u64,0),~@as(u64,0),~@as(u64,0),~@as(u64,0)})); }
test "rigid consensus with outlier" {
    const a=[_]Correspondence{
        .{.prev=.{0,0,1},.curr=.{1,2,4}},
        .{.prev=.{1,0,1},.curr=.{1,3,4}},
        .{.prev=.{0,1,1},.curr=.{0,2,4}},
        .{.prev=.{1,2,2},.curr=.{-1,3,5}},
        .{.prev=.{2,0,1},.curr=.{20,20,20}},
    };
    var mask:[a.len]bool=undefined;
    const result=ransac3(&a,0.01,100,4,42,&mask).?;
    try std.testing.expectEqual(@as(usize,4),result.inliers);
    try std.testing.expect(!mask[4]);
    try std.testing.expect(residual2(result.pose,a[0])<1e-6);
}

// Horn's least-squares rigid alignment, using a symmetric 4x4 Jacobi eigensolver.
// mask selects the consensus set. Returns null for insufficient or collinear data.
pub fn refineHorn(pairs: []const Correspondence, mask: []const bool) ?Pose {
    if (mask.len < pairs.len) return null;
    const V = @Vector(3,f64);
    var a: V = @splat(0); var b: V = @splat(0); var n: usize = 0;
    for (pairs,mask[0..pairs.len]) |p,m| {
        if (!m) continue;
        a += @as(V,@floatCast(p.prev)); b += @as(V,@floatCast(p.curr)); n+=1;
    }
    if (n<3) return null;
    const count: V = @splat(@as(f64,@floatFromInt(n)));
    a/=count; b/=count;
    var s: [3][3]f64 = .{.{0,0,0},.{0,0,0},.{0,0,0}};
    var axis: Vec3 = @splat(0); var longest: f32 = 0;
    for (pairs,mask[0..pairs.len]) |p,m| {
        if (!m) continue;
        const x = @as(V,@floatCast(p.prev))-a;
        const y = @as(V,@floatCast(p.curr))-b;
        const d: Vec3 = @floatCast(x);
        if (dot(d,d)>longest) { longest=dot(d,d); axis=d; }
        for (0..3) |i| { for (0..3) |j| s[i][j]+=x[i]*y[j]; }
    }
    if (longest<1e-12) return null;
    var noncollinear=false;
    for (pairs,mask[0..pairs.len]) |p,m| {
        if (!m) continue;
        const d: Vec3 = @floatCast(@as(V,@floatCast(p.prev))-a);
        const c=cross(axis,d);
        if (dot(c,c)>longest*longest*1e-8) { noncollinear=true; break; }
    }
    if (!noncollinear) return null;
    const xx=s[0][0]; const xy=s[0][1]; const xz=s[0][2];
    const yx=s[1][0]; const yy=s[1][1]; const yz=s[1][2];
    const zx=s[2][0]; const zy=s[2][1]; const zz=s[2][2];
    var h=[4][4]f64{
        .{xx+yy+zz,yz-zy,zx-xz,xy-yx},
        .{yz-zy,xx-yy-zz,xy+yx,zx+xz},
        .{zx-xz,xy+yx,-xx+yy-zz,yz+zy},
        .{xy-yx,zx+xz,yz+zy,-xx-yy+zz},
    };
    var eigen=[4][4]f64{.{1,0,0,0},.{0,1,0,0},.{0,0,1,0},.{0,0,0,1}};
    // Cyclic Jacobi rotations; columns of eigen are eigenvectors.
    for (0..20) |_| {
        for (0..4) |i| { for (i+1..4) |j| {
            const off=h[i][j];
            if (@abs(off)<1e-14*(@abs(h[i][i])+@abs(h[j][j])+1e-30)) continue;
            const angle=0.5*std.math.atan2(2*off,h[j][j]-h[i][i]);
            const c=@cos(angle); const sn=@sin(angle);
            const ii=h[i][i]; const jj=h[j][j];
            for (0..4) |k| {
                if (k!=i and k!=j) {
                    const ki=h[k][i]; const kj=h[k][j];
                    h[k][i]=c*ki-sn*kj; h[i][k]=h[k][i];
                    h[k][j]=sn*ki+c*kj; h[j][k]=h[k][j];
                }
                const vi=eigen[k][i]; const vj=eigen[k][j];
                eigen[k][i]=c*vi-sn*vj; eigen[k][j]=sn*vi+c*vj;
            }
            h[i][i]=c*c*ii-2*c*sn*off+sn*sn*jj;
            h[j][j]=sn*sn*ii+2*c*sn*off+c*c*jj;
            h[i][j]=0; h[j][i]=0;
        } }
    }
    var k: usize=0;
    for (1..4) |i| { if (h[i][i]>h[k][k]) k=i; }
    const w=eigen[0][k]; const x=eigen[1][k]; const y=eigen[2][k]; const z=eigen[3][k];
    const r=[3]V{
        .{1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)},
        .{2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)},
        .{2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)},
    };
    var pose=Pose{.r=undefined,.t=@splat(0)};
    for (0..3) |i| pose.r[i]=@floatCast(r[i]);
    pose.t=@floatCast(b-@as(V,.{@reduce(.Add,r[0]*a),@reduce(.Add,r[1]*a),@reduce(.Add,r[2]*a)}));
    return pose;
}

test "Horn refinement rotation and translation" {
    const a=[_]Correspondence{
        .{.prev=.{0,0,1},.curr=.{1,2,4}},
        .{.prev=.{1,0,1},.curr=.{1,3,4}},
        .{.prev=.{0,1,1},.curr=.{0,2,4}},
        .{.prev=.{1,2,2},.curr=.{-1,3,5}},
    };
    const mask=[_]bool{true,true,true,true};
    const pose=refineHorn(&a,&mask).?;
    for (a) |p| try std.testing.expect(residual2(pose,p)<1e-6);
}