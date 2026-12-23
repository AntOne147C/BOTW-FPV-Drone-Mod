"""Writes src/shaders.h: the overlay's shaders, assembled here so that building needs no shader compiler.

In GLSL they would be:
    vertex:    gl_Position = vec4((gl_VertexIndex & 1) * 4 - 1, (gl_VertexIndex & 2) * 2 - 1, 0, 1); // covers the screen
    fragment:  color = texelFetch(picture, ivec2(gl_FragCoord.xy) - corner, 0);                      // corner = push constant
    deep:      the same, hidden by what the game drew in front of it:
               // push constants: ivec2 corner; int shown; vec4 place (origin, scale); vec4 lens (last texel, a, b);
               //                 vec4 depths (middle, range, before, after); float sharp
               ivec2 at = ivec2(gl_FragCoord.xy) - corner;
               color = texelFetch(picture, at, 0);
               float mine = depths.x + (texelFetch(picture, at + ivec2(shown, 0), 0).a - 0.5) * depths.y;
               float seen = 0;
               for each of the four corners c of the pixel (-0.5 or 0.5) {
                   ivec2 there = ivec2(clamp((gl_FragCoord.xy - place.xy) * place.zw + c, vec2(0), lens.xy));
                   float world = lens.z / (lens.w - texelFetch(depth, there, 0).r); // distance of what the game drew
                   seen += clamp((world - mine + depths.z) * sharp, 0, 1) * clamp((mine + depths.w - world) * sharp, 0, 1);
               }
               color.a *= seen / 4;
"""
import os
import struct


class Module:
    def __init__(self):
        self.words, self.count = [], 0

    def id(self):
        self.count += 1
        return self.count

    def op(self, code, *operands):
        self.words += [(len(operands) + 1) << 16 | code, *operands]

    def make(self, code, *operands):
        """Instruction whose result comes first (types)."""
        result = self.id()
        self.op(code, result, *operands)
        return result

    def value(self, code, type_, *operands):
        """Instruction with a type, then a result."""
        result = self.id()
        self.op(code, type_, result, *operands)
        return result

    def binary(self):
        return [0x07230203, 0x00010000, 0, self.count + 1, 0] + self.words


MAIN = list(struct.unpack('<2I', b'main\0\0\0\0'))
f32 = lambda v: struct.unpack('<I', struct.pack('<f', v))[0]


def vertex():
    m = Module()
    main, index, position = m.id(), m.id(), m.id()
    m.op(17, 1)                                     # Capability Shader
    m.op(14, 0, 1)                                  # MemoryModel Logical GLSL450
    m.op(15, 0, main, *MAIN, index, position)       # EntryPoint Vertex
    m.op(71, index, 11, 42)                         # BuiltIn VertexIndex
    m.op(71, position, 11, 0)                       # BuiltIn Position
    void = m.make(19)
    function = m.make(33, void)
    i32, f = m.make(21, 32, 1), m.make(22, 32)
    vec4 = m.make(23, f, 4)
    in_int, out_vec4 = m.make(32, 1, i32), m.make(32, 3, vec4)
    one, two = m.value(43, i32, 1), m.value(43, i32, 2)
    f0, f1, f2, f4 = (m.value(43, f, f32(v)) for v in (0, 1, 2, 4))
    m.op(59, in_int, index, 1)
    m.op(59, out_vec4, position, 3)
    m.op(54, void, main, 0, function)
    m.make(248)
    i = m.value(61, i32, index)
    x = m.value(111, f, m.value(199, i32, i, one))
    y = m.value(111, f, m.value(199, i32, i, two))
    x = m.value(131, f, m.value(133, f, x, f4), f1)
    y = m.value(131, f, m.value(133, f, y, f2), f1)
    m.op(62, position, m.value(80, vec4, x, y, f0, f1))
    m.op(253)
    m.op(56)
    return m.binary()


def fragment():
    m = Module()
    main, coord, color, picture = m.id(), m.id(), m.id(), m.id()
    m.op(17, 1)
    m.op(14, 0, 1)
    m.op(15, 4, main, *MAIN, coord, color)          # EntryPoint Fragment
    m.op(16, main, 7)                               # OriginUpperLeft
    void = m.id()
    block = m.id()
    m.op(71, coord, 11, 15)                         # BuiltIn FragCoord
    m.op(71, color, 30, 0)                          # Location 0
    m.op(71, picture, 34, 0)                        # DescriptorSet 0
    m.op(71, picture, 33, 0)                        # Binding 0
    m.op(71, block, 2)                              # Block
    m.op(72, block, 0, 35, 0)                       # Offset 0
    m.op(19, void)
    function = m.make(33, void)
    i32, f = m.make(21, 32, 1), m.make(22, 32)
    vec2, vec4, ivec2 = m.make(23, f, 2), m.make(23, f, 4), m.make(23, i32, 2)
    image = m.make(25, f, 1, 0, 0, 0, 1, 0)         # 2D, sampled
    m.op(30, block, ivec2)
    in_vec4, out_vec4 = m.make(32, 1, vec4), m.make(32, 3, vec4)
    ptr_image, ptr_block, ptr_ivec2 = m.make(32, 0, image), m.make(32, 9, block), m.make(32, 9, ivec2)
    zero = m.value(43, i32, 0)
    m.op(59, in_vec4, coord, 1)
    m.op(59, out_vec4, color, 3)
    m.op(59, ptr_image, picture, 0)
    push = m.value(59, ptr_block, 9)
    m.op(54, void, main, 0, function)
    m.make(248)
    c = m.value(61, vec4, coord)
    pixel = m.value(110, ivec2, m.value(79, vec2, c, c, 0, 1))
    corner = m.value(61, ivec2, m.value(65, ptr_ivec2, push, zero))
    texel = m.value(130, ivec2, pixel, corner)
    m.op(62, color, m.value(95, vec4, m.value(61, image, picture), texel, 2, zero))
    m.op(253)
    m.op(56)
    return m.binary()


def deep():
    m = Module()
    main, coord, color, picture, depth, block = (m.id() for _ in range(6))
    m.op(17, 1)
    glsl = m.id()
    m.op(11, glsl, *struct.unpack('<4I', b'GLSL.std.450\0\0\0\0'))
    m.op(14, 0, 1)
    m.op(15, 4, main, *MAIN, coord, color)
    m.op(16, main, 7)
    m.op(71, coord, 11, 15)
    m.op(71, color, 30, 0)
    for binding, variable in enumerate((picture, depth)):
        m.op(71, variable, 34, 0)
        m.op(71, variable, 33, binding)
    m.op(71, block, 2)
    for member, offset in enumerate((0, 8, 16, 32, 48, 64)):
        m.op(72, block, member, 35, offset)
    void = m.make(19)
    function = m.make(33, void)
    i32, f = m.make(21, 32, 1), m.make(22, 32)
    vec2, vec4, ivec2 = m.make(23, f, 2), m.make(23, f, 4), m.make(23, i32, 2)
    image = m.make(25, f, 1, 0, 0, 0, 1, 0)
    m.op(30, block, ivec2, i32, vec4, vec4, vec4, f)
    in_vec4, out_vec4, ptr_image, ptr_block = m.make(32, 1, vec4), m.make(32, 3, vec4), m.make(32, 0, image), m.make(32, 9, block)
    ptr = {t: m.make(32, 9, t) for t in (ivec2, i32, vec4, f)}
    index = [m.value(43, i32, i) for i in range(6)]
    f0, f1, half, minus, quarter = (m.value(43, f, f32(v)) for v in (0, 1, 0.5, -0.5, 0.25))
    m.op(59, in_vec4, coord, 1)
    m.op(59, out_vec4, color, 3)
    m.op(59, ptr_image, picture, 0)
    m.op(59, ptr_image, depth, 0)
    push = m.value(59, ptr_block, 9)
    m.op(54, void, main, 0, function)
    m.make(248)
    member = lambda t, i: m.value(61, t, m.value(65, ptr[t], push, index[i]))
    part = lambda v, i: m.value(81, f, v, i)
    add, sub, mul = (lambda a, b, code=code: m.value(code, f, a, b) for code in (129, 131, 133))
    clamp = lambda v, low, high: m.value(12, f, glsl, 43, v, low, high)
    c = m.value(61, vec4, coord)
    at = m.value(130, ivec2, m.value(110, ivec2, m.value(79, vec2, c, c, 0, 1)), member(ivec2, 0))
    mine_image = m.value(61, image, picture)
    texel = m.value(95, vec4, mine_image, at, 2, index[0])
    aside = m.value(128, ivec2, at, m.value(80, ivec2, member(i32, 1), index[0]))
    place, lens, depths, sharp = member(vec4, 2), member(vec4, 3), member(vec4, 4), member(f, 5)
    code = part(m.value(95, vec4, mine_image, aside, 2, index[0]), 3)
    mine = add(part(depths, 0), mul(sub(code, half), part(depths, 1)))
    world_image = m.value(61, image, depth)
    x, y = (mul(sub(part(c, i), part(place, i)), part(place, i + 2)) for i in (0, 1))
    seen = f0
    for dx in (minus, half):
        for dy in (minus, half):
            there = m.value(80, vec2, clamp(add(x, dx), f0, part(lens, 0)), clamp(add(y, dy), f0, part(lens, 1)))
            raw = part(m.value(95, vec4, world_image, m.value(110, ivec2, there), 2, index[0]), 0)
            away = sub(m.value(136, f, part(lens, 2), sub(part(lens, 3), raw)), mine)
            front = clamp(mul(add(away, part(depths, 2)), sharp), f0, f1)
            back = clamp(mul(sub(part(depths, 3), away), sharp), f0, f1)
            seen = add(seen, mul(front, back))
    alpha = mul(part(texel, 3), mul(seen, quarter))
    m.op(62, color, m.value(80, vec4, part(texel, 0), part(texel, 1), part(texel, 2), alpha))
    m.op(253)
    m.op(56)
    return m.binary()


def array(name, words):
    rows = [', '.join('0x%08X' % w for w in words[i:i + 10]) for i in range(0, len(words), 10)]
    return 'constexpr uint32_t %s[] = {\n    %s\n};\n' % (name, ',\n    '.join(rows))


target = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'shaders.h')
with open(target, 'w', newline='\n') as out:
    out.write('#pragma once\n#include <cstdint>\n\n// SPIR-V written by tools/make_shaders.py, which says what it does. Don\'t edit.\n')
    out.write(array('kVertexShader', vertex()) + array('kFragmentShader', fragment()) + array('kDeepShader', deep()))
