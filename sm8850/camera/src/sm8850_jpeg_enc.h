#ifndef SM8850_JPEG_ENC_H
#define SM8850_JPEG_ENC_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace OHOS::Camera {

// Minimal, self-contained ITU-T T.81 Baseline YCbCr 4:2:0 JPEG encoder (quality ~85)
class Sm8850JpegEncoder {
public:
    static bool EncodeRgb24(const uint8_t *rgb, int width, int height,
                            std::vector<uint8_t> &out, int quality = 85)
    {
        if (!rgb || width <= 0 || height <= 0) {
            return false;
        }
        out.clear();
        out.reserve(static_cast<size_t>(width) * height / 3 + 4096);

        static const uint8_t kStdLumQuant[64] = {
            16,11,10,16,24,40,51,61, 12,12,14,19,26,58,60,55,
            14,13,16,24,40,57,69,56, 14,17,22,29,51,87,80,62,
            18,22,37,56,68,109,103,77, 24,35,55,64,81,104,113,92,
            49,64,78,87,103,121,120,101, 72,92,95,98,112,100,103,99
        };
        static const uint8_t kStdChrQuant[64] = {
            17,18,24,47,99,99,99,99, 18,21,26,66,99,99,99,99,
            24,26,56,99,99,99,99,99, 47,66,99,99,99,99,99,99,
            99,99,99,99,99,99,99,99, 99,99,99,99,99,99,99,99,
            99,99,99,99,99,99,99,99, 99,99,99,99,99,99,99,99
        };
        static const uint8_t kZigZag[64] = {
             0, 1, 8,16, 9, 2, 3,10, 17,24,32,25,18,11, 4, 5,
            12,19,26,33,40,48,41,34, 27,20,13, 6, 7,14,21,28,
            35,42,49,56,57,50,43,36, 29,22,15,23,30,37,44,51,
            58,59,52,45,38,31,39,46, 53,60,61,54,47,55,62,63
        };

        int q = std::max(10, std::min(98, quality));
        int scale = (q < 50) ? (5000 / q) : (200 - q * 2);
        uint8_t qLum[64], qChr[64];
        float fLum[64], fChr[64];
        for (int i = 0; i < 64; i++) {
            int lv = (kStdLumQuant[i] * scale + 50) / 100;
            int cv = (kStdChrQuant[i] * scale + 50) / 100;
            qLum[i] = static_cast<uint8_t>(std::max(1, std::min(255, lv)));
            qChr[i] = static_cast<uint8_t>(std::max(1, std::min(255, cv)));
        }

        // Precompute AAN DCT scale factors (inv(8 * aan[u] * aan[v] * Q[u,v]))
        static const float kAan[8] = {
            1.0f, 1.387039845f, 1.306562965f, 1.175875602f,
            1.0f, 0.785694958f, 0.541196100f, 0.275899379f
        };
        for (int row = 0; row < 8; row++) {
            for (int col = 0; col < 8; col++) {
                int idx = row * 8 + col;
                float s = 1.0f / (8.0f * kAan[row] * kAan[col]);
                fLum[idx] = s / static_cast<float>(qLum[idx]);
                fChr[idx] = s / static_cast<float>(qChr[idx]);
            }
        }

        // Standard Annex K Huffman tables
        static const uint8_t kDcLumBits[16] = {0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
        static const uint8_t kDcLumVals[12] = {0,1,2,3,4,5,6,7,8,9,10,11};
        static const uint8_t kDcChrBits[16] = {0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
        static const uint8_t kDcChrVals[12] = {0,1,2,3,4,5,6,7,8,9,10,11};
        static const uint8_t kAcLumBits[16] = {0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,0x7d};
        static const uint8_t kAcLumVals[162] = {
            0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
            0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
            0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
            0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
            0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
            0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
            0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
            0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
            0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
            0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
            0xf9,0xfa
        };
        static const uint8_t kAcChrBits[16] = {0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,0x77};
        static const uint8_t kAcChrVals[162] = {
            0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
            0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
            0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
            0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
            0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
            0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
            0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
            0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
            0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
            0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
            0xf9,0xfa
        };

        struct HuffCode { uint16_t code; uint8_t len; };
        auto buildHuff = [](const uint8_t *bits, const uint8_t *vals, HuffCode tbl[256]) {
            memset(tbl, 0, sizeof(HuffCode) * 256);
            uint16_t code = 0;
            int idx = 0;
            for (int len = 1; len <= 16; len++) {
                for (int i = 0; i < bits[len - 1]; i++) {
                    tbl[vals[idx++]] = { code++, static_cast<uint8_t>(len) };
                }
                code <<= 1;
            }
        };
        HuffCode dcLum[256], dcChr[256], acLum[256], acChr[256];
        buildHuff(kDcLumBits, kDcLumVals, dcLum);
        buildHuff(kDcChrBits, kDcChrVals, dcChr);
        buildHuff(kAcLumBits, kAcLumVals, acLum);
        buildHuff(kAcChrBits, kAcChrVals, acChr);

        auto putU8 = [&](uint8_t v) { out.push_back(v); };
        auto putU16 = [&](uint16_t v) { out.push_back(v >> 8); out.push_back(v & 0xFF); };

        // SOI + JFIF APP0
        putU16(0xFFD8);
        putU16(0xFFE0); putU16(16);
        out.insert(out.end(), {'J','F','I','F',0, 1,1, 0, 0,1, 0,1, 0,0});

        // DQT Lum (0) + Chr (1)
        putU16(0xFFDB); putU16(2 + 2 * 65);
        putU8(0x00); for (int i = 0; i < 64; i++) putU8(qLum[kZigZag[i]]);
        putU8(0x01); for (int i = 0; i < 64; i++) putU8(qChr[kZigZag[i]]);

        // SOF0 (Baseline DCT, 4:2:0)
        putU16(0xFFC0); putU16(17);
        putU8(8); putU16(static_cast<uint16_t>(height)); putU16(static_cast<uint16_t>(width));
        putU8(3);
        putU8(1); putU8(0x22); putU8(0); // Y: 2x2
        putU8(2); putU8(0x11); putU8(1); // Cb: 1x1
        putU8(3); putU8(0x11); putU8(1); // Cr: 1x1

        // DHT
        auto writeDht = [&](uint8_t info, const uint8_t *bits, const uint8_t *vals, int nVals) {
            putU16(0xFFC4); putU16(static_cast<uint16_t>(2 + 1 + 16 + nVals));
            putU8(info);
            out.insert(out.end(), bits, bits + 16);
            out.insert(out.end(), vals, vals + nVals);
        };
        writeDht(0x00, kDcLumBits, kDcLumVals, 12);
        writeDht(0x10, kAcLumBits, kAcLumVals, 162);
        writeDht(0x01, kDcChrBits, kDcChrVals, 12);
        writeDht(0x11, kAcChrBits, kAcChrVals, 162);

        // SOS
        putU16(0xFFDA); putU16(12);
        putU8(3);
        putU8(1); putU8(0x00);
        putU8(2); putU8(0x11);
        putU8(3); putU8(0x11);
        putU8(0); putU8(63); putU8(0);

        uint32_t bitBuf = 0;
        int bitCnt = 0;
        auto emitBits = [&](uint16_t code, int len) {
            bitBuf = (bitBuf << len) | (code & ((1u << len) - 1u));
            bitCnt += len;
            while (bitCnt >= 8) {
                bitCnt -= 8;
                uint8_t b = static_cast<uint8_t>((bitBuf >> bitCnt) & 0xFF);
                out.push_back(b);
                if (b == 0xFF) out.push_back(0x00);
            }
        };

        auto encodeBlock = [&](float blk[64], const float fq[64], const HuffCode dcH[256],
                               const HuffCode acH[256], int &prevDc) {
            // 1D AAN DCT on rows
            for (int r = 0; r < 64; r += 8) {
                float t0 = blk[r+0] + blk[r+7], t7 = blk[r+0] - blk[r+7];
                float t1 = blk[r+1] + blk[r+6], t6 = blk[r+1] - blk[r+6];
                float t2 = blk[r+2] + blk[r+5], t5 = blk[r+2] - blk[r+5];
                float t3 = blk[r+3] + blk[r+4], t4 = blk[r+3] - blk[r+4];
                float t10 = t0 + t3, t13 = t0 - t3, t11 = t1 + t2, t12 = t1 - t2;
                blk[r+0] = t10 + t11; blk[r+4] = t10 - t11;
                float z1 = (t12 + t13) * 0.707106781f;
                blk[r+2] = t13 + z1; blk[r+6] = t13 - z1;
                t10 = t4 + t5; t11 = t5 + t6; t12 = t6 + t7;
                float z5 = (t10 - t12) * 0.382683433f;
                float z2 = 0.541196100f * t10 + z5;
                float z4 = 1.306562965f * t12 + z5;
                float z3 = t11 * 0.707106781f;
                float z11 = t7 + z3, z13 = t7 - z3;
                blk[r+5] = z13 + z2; blk[r+3] = z13 - z2;
                blk[r+1] = z11 + z4; blk[r+7] = z11 - z4;
            }
            // 1D AAN DCT on cols
            for (int c = 0; c < 8; c++) {
                float t0 = blk[c+0]  + blk[c+56], t7 = blk[c+0]  - blk[c+56];
                float t1 = blk[c+8]  + blk[c+48], t6 = blk[c+8]  - blk[c+48];
                float t2 = blk[c+16] + blk[c+40], t5 = blk[c+16] - blk[c+40];
                float t3 = blk[c+24] + blk[c+32], t4 = blk[c+24] - blk[c+32];
                float t10 = t0 + t3, t13 = t0 - t3, t11 = t1 + t2, t12 = t1 - t2;
                blk[c+0] = t10 + t11; blk[c+32] = t10 - t11;
                float z1 = (t12 + t13) * 0.707106781f;
                blk[c+16] = t13 + z1; blk[c+48] = t13 - z1;
                t10 = t4 + t5; t11 = t5 + t6; t12 = t6 + t7;
                float z5 = (t10 - t12) * 0.382683433f;
                float z2 = 0.541196100f * t10 + z5;
                float z4 = 1.306562965f * t12 + z5;
                float z3 = t11 * 0.707106781f;
                float z11 = t7 + z3, z13 = t7 - z3;
                blk[c+40] = z13 + z2; blk[c+24] = z13 - z2;
                blk[c+8]  = z11 + z4; blk[c+56] = z11 - z4;
            }
            int zz[64];
            for (int i = 0; i < 64; i++) {
                int idx = kZigZag[i];
                zz[i] = static_cast<int>(std::lround(blk[idx] * fq[idx]));
            }
            auto bitSize = [](int v) {
                int a = v < 0 ? -v : v;
                int s = 0;
                while (a) { a >>= 1; s++; }
                return s;
            };
            int diff = zz[0] - prevDc;
            prevDc = zz[0];
            int s = bitSize(diff);
            emitBits(dcH[s].code, dcH[s].len);
            if (s > 0) emitBits(static_cast<uint16_t>(diff < 0 ? diff + (1 << s) - 1 : diff), s);

            int lastNz = 63;
            while (lastNz > 0 && zz[lastNz] == 0) lastNz--;
            int zeros = 0;
            for (int i = 1; i <= lastNz; i++) {
                if (zz[i] == 0) {
                    zeros++;
                } else {
                    while (zeros >= 16) {
                        emitBits(acH[0xF0].code, acH[0xF0].len);
                        zeros -= 16;
                    }
                    int acs = bitSize(zz[i]);
                    uint8_t sym = static_cast<uint8_t>((zeros << 4) | acs);
                    emitBits(acH[sym].code, acH[sym].len);
                    emitBits(static_cast<uint16_t>(zz[i] < 0 ? zz[i] + (1 << acs) - 1 : zz[i]), acs);
                    zeros = 0;
                }
            }
            if (lastNz < 63) emitBits(acH[0x00].code, acH[0x00].len);
        };

        int dcY = 0, dcCb = 0, dcCr = 0;
        float yBlk[4][64], cbBlk[64], crBlk[64];
        for (int mcuY = 0; mcuY < height; mcuY += 16) {
            for (int mcuX = 0; mcuX < width; mcuX += 16) {
                for (int cy = 0; cy < 8; cy++) {
                    for (int cx = 0; cx < 8; cx++) {
                        float cbSum = 0.0f, crSum = 0.0f;
                        for (int dy = 0; dy < 2; dy++) {
                            int sy = std::min(height - 1, mcuY + cy * 2 + dy);
                            int subY = (cy * 2 + dy) >> 3;
                            int by = (cy * 2 + dy) & 7;
                            const uint8_t *row = rgb + static_cast<size_t>(sy) * width * 3;
                            for (int dx = 0; dx < 2; dx++) {
                                int sx = std::min(width - 1, mcuX + cx * 2 + dx);
                                int subX = (cx * 2 + dx) >> 3;
                                int bx = (cx * 2 + dx) & 7;
                                float r = row[sx * 3 + 0];
                                float g = row[sx * 3 + 1];
                                float b = row[sx * 3 + 2];
                                float yv =  0.29900f * r + 0.58700f * g + 0.11400f * b - 128.0f;
                                cbSum   += -0.16874f * r - 0.33126f * g + 0.50000f * b;
                                crSum   +=  0.50000f * r - 0.41869f * g - 0.08131f * b;
                                yBlk[subY * 2 + subX][by * 8 + bx] = yv;
                            }
                        }
                        cbBlk[cy * 8 + cx] = cbSum * 0.25f;
                        crBlk[cy * 8 + cx] = crSum * 0.25f;
                    }
                }
                encodeBlock(yBlk[0], fLum, dcLum, acLum, dcY);
                encodeBlock(yBlk[1], fLum, dcLum, acLum, dcY);
                encodeBlock(yBlk[2], fLum, dcLum, acLum, dcY);
                encodeBlock(yBlk[3], fLum, dcLum, acLum, dcY);
                encodeBlock(cbBlk, fChr, dcChr, acChr, dcCb);
                encodeBlock(crBlk, fChr, dcChr, acChr, dcCr);
            }
        }
        if (bitCnt > 0) emitBits(0x7F, 8 - bitCnt);
        putU16(0xFFD9);
        return true;
    }
};

} // namespace OHOS::Camera

#endif /* SM8850_JPEG_ENC_H */
