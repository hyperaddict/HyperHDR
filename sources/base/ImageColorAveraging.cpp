/* ImageColorAveraging.cpp
*
*  MIT License
*
*  Copyright (c) 2020-2026 awawa-dev
*
*  Project homesite: https://github.com/awawa-dev/HyperHDR
*
*  Permission is hereby granted, free of charge, to any person obtaining a copy
*  of this software and associated documentation files (the "Software"), to deal
*  in the Software without restriction, including without limitation the rights
*  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
*  copies of the Software, and to permit persons to whom the Software is
*  furnished to do so, subject to the following conditions:
*
*  The above copyright notice and this permission notice shall be included in all
*  copies or substantial portions of the Software.

*  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
*  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
*  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
*  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
*  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
*  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
*  SOFTWARE.
*/

#include <base/ImageColorAveraging.h>
#include <base/ImageToLedManager.h>
#include <infinite-color-engine/InfiniteProcessing.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <ranges>
#include <iterator>

#define push_back_index(list, index) list.push_back((index) * 3)

using namespace hyperhdr;
using namespace linalg::aliases;

ImageColorAveraging::ImageColorAveraging(
				const LoggerName& _log,
				const int mappingType,
				const bool sparseProcessing,
				const unsigned width,
				const unsigned height,
				const unsigned horizontalBorder,
				const unsigned verticalBorder,
				const quint8 /*instanceIndex*/,
				const std::vector<LedString::Led>& leds)
	: _width(width)
	, _height(height)
	, _sparseProcessing(sparseProcessing)
	, _horizontalBorder(horizontalBorder)
	, _verticalBorder(verticalBorder)
	, _colorsMap()
	, _colorGroups()
{
	Q_ASSERT(_width > 2 * _verticalBorder);
	Q_ASSERT(_height > 2 * _horizontalBorder);
	Q_ASSERT(_width < 10000);
	Q_ASSERT(_height < 10000);

	_mappingType = mappingType;

	_colorsMap.reserve(leds.size());

	const int32_t xOffset = _verticalBorder;
	const int32_t actualWidth = _width - 2 * _verticalBorder;
	const int32_t yOffset = _horizontalBorder;
	const int32_t actualHeight = _height - 2 * _horizontalBorder;

	size_t   totalCount = 0;
	size_t   totalCapasity = 0;

	for (int ledIndex = -1; const LedString::Led& led : leds)
	{
		ledIndex++;

		if ((led.maxX_frac - led.minX_frac) < 1e-6 || (led.maxY_frac - led.minY_frac) < 1e-6)
		{
			_colorsMap.emplace_back();
			continue;
		}

		int32_t minX_idx = xOffset + int32_t(qRound(actualWidth * led.minX_frac));
		int32_t maxX_idx = xOffset + int32_t(qRound(actualWidth * led.maxX_frac));
		int32_t minY_idx = yOffset + int32_t(qRound(actualHeight * led.minY_frac));
		int32_t maxY_idx = yOffset + int32_t(qRound(actualHeight * led.maxY_frac));

		minX_idx = qMin(minX_idx, xOffset + actualWidth - 1);
		if (minX_idx == maxX_idx)
		{
			maxX_idx++;
		}
		minY_idx = qMin(minY_idx, yOffset + actualHeight - 1);
		if (minY_idx == maxY_idx)
		{
			maxY_idx++;
		}

		const int32_t maxYLedCount = qMin(maxY_idx, yOffset + actualHeight);
		const int32_t maxXLedCount = qMin(maxX_idx, xOffset + actualWidth);
		const int32_t realYLedCount = qAbs(maxYLedCount - minY_idx);
		const int32_t realXLedCount = qAbs(maxXLedCount - minX_idx);

		bool   sparseIndexes = sparseProcessing;
		size_t totalSize = static_cast<size_t>(realYLedCount) * realXLedCount;

		if (!sparseIndexes && totalSize > 1600)
		{
			Warning(_log, "This is large image area for lamp: {:d}. It contains {:d} indexes for captured video frame so reduce it by four. Enabling 'sparse processing' option for you. Consider to enable it permanently in the processing configuration to hide that warning.", ledIndex, totalSize);
			sparseIndexes = true;
		}

		const int32_t increment = (sparseIndexes) ? 2 : 1;

		totalCount += _colorsMap.emplace_back([&]{
			std::vector<uint32_t> ledColor;
			if (!led.disabled)
			{
				ledColor.reserve((sparseIndexes) ? ((static_cast<unsigned long long>(realYLedCount / 2)) + (realYLedCount % 2)) * ((realXLedCount / 2) + (realXLedCount % 2)) : totalSize);

				for (int32_t y = minY_idx; y < maxYLedCount; y += increment)
				{
					for (int32_t x = minX_idx; x < maxXLedCount; x += increment)
					{
						push_back_index(ledColor, y * width + x);
					}
				}
			}
			return ledColor;
		}()).size();
		totalCapasity += _colorsMap.back().capacity();

		if (led.group > 0)
		{
			if (_colorGroups.contains(led.group))
			{
				int master = _colorGroups[led.group].front();
				auto& dest_vec = _colorsMap[master];
				auto& source_vec = _colorsMap.back();

				dest_vec.insert(
					dest_vec.end(),
					std::make_move_iterator(source_vec.begin()),
					std::make_move_iterator(source_vec.end())
				);

				source_vec.clear();
			}
			_colorGroups[led.group].push_back(ledIndex);
		}
	}
	Info(_log, "Total index number is: {:d} (memory: {:d}). User sparse processing is: {:s}, image size: {:d} x {:d}, area number: {:d}",
		totalCount, totalCapasity, (sparseProcessing) ? "enabled" : "disabled", width, height, leds.size());

	_lastLedBins.assign(_colorsMap.size(), -1);
}

unsigned ImageColorAveraging::width() const
{
	return _width;
}

unsigned ImageColorAveraging::height() const
{
	return _height;
}

unsigned ImageColorAveraging::horizontalBorder() const
{
	return _horizontalBorder;
}

unsigned ImageColorAveraging::verticalBorder() const {
	return _verticalBorder;
}

void ImageColorAveraging::process(std::vector<float3>& ledColors, const Image<ColorRgb>& image)
{
	ledColors.clear();
	ledColors.reserve(_colorsMap.size());

	switch (_mappingType)
	{
		case 1: getUnicolorForLeds(ledColors, image); break;
		case 2: ledColors.resize(_colorsMap.size(), calcUnicolorDominant(image)); break;
		case 3: getMulticolorDominantForLeds(ledColors, image); break;
		case 4: ledColors.resize(_colorsMap.size(), calcUnicolorScene(image)); break;
		default: getMulticolorForLeds(ledColors, image);
	}

	if (!_colorGroups.empty() && !isUnicolorMode())
	{
		for (auto& group : _colorGroups)
		{
			const auto& combined = ledColors[group.second.front()];
			for (int g = 1; g < static_cast<int>(group.second.size()); g++)
			{
				ledColors[group.second[g]] = combined;
			}
		}
	}
}

void  ImageColorAveraging::getUnicolorForLeds(std::vector<float3>& ledColors, const Image<ColorRgb>& image) const
{
	ledColors.resize(_colorsMap.size(), calcUnicolorForLeds(image));
}


void ImageColorAveraging::getMulticolorForLeds(std::vector<float3>& ledColors, const Image<ColorRgb>& image) const
{
	for (auto colors = _colorsMap.begin(); colors != _colorsMap.end(); ++colors)
	{
		ledColors.push_back(calcMulticolorForLeds(image, *colors));
	}
}

float3 ImageColorAveraging::calcMulticolorForLeds(const Image<ColorRgb>& image, const std::vector<uint32_t>& colors) const
{
	if (colors.empty())
	{
		return float3{ 0, 0, 0 };
	}

	linalg::vec<uint_fast64_t, 3> sumLinear(0, 0, 0);

	const uint8_t* imgData = image.rawMem();

	for (const uint32_t colorOffset : colors)
	{		
		sumLinear += InfiniteProcessing::srgbNonlinearToLinear(byte3(imgData[colorOffset], imgData[colorOffset + 1], imgData[colorOffset + 2]));
	}

	auto averageLinear = (static_cast<float3>(sumLinear) / static_cast<float>(colors.size())) / 65535.0f;

	return averageLinear;
}

float3 ImageColorAveraging::calcUnicolorForLeds(const Image<ColorRgb>& image) const
{
	uint_fast64_t sum = 0;
	linalg::vec<uint_fast64_t, 3> sumLinear(0, 0, 0);

	const uint8_t* imgData = image.rawMem();
	const uint32_t rowSize = image.width() * static_cast<uint32_t>(sizeof(ColorRgb));
	const uint32_t increment = (_sparseProcessing) ? 2 : 1;

	for (uint32_t y = 0; y < image.height(); y += increment)
	{
		for (uint32_t colorOffset = y * rowSize; colorOffset < y * rowSize + rowSize; colorOffset += increment * static_cast<uint32_t>(sizeof(ColorRgb)))
		{
			sumLinear += InfiniteProcessing::srgbNonlinearToLinear(byte3(imgData[colorOffset], imgData[colorOffset + 1], imgData[colorOffset + 2]));
			sum++;
		}
	}

	auto averageLinear = (static_cast<float3>(sumLinear) / static_cast<float>(sum)) / 65535.0f;

	return averageLinear;
}


/*
*  Dominant color modes
*
*  Instead of averaging every pixel (which pulls mixed scenes toward grey/white),
*  pixels are sorted into a coarse RGB histogram and the most common color cluster
*  wins. The output is the linear average of the pixels in the winning cluster and
*  its direct neighbours, so it stays smooth while keeping the scene's real hue.
*
*  - Near-black pixels are ignored so letterbox bars and dark borders do not win.
*    If almost everything is dark, the regular mean is returned (dark scene stays dark).
*  - Hysteresis: the previous winner is kept unless a new cluster is clearly bigger,
*    which stops flicker when two colors cover similar areas.
*/

namespace
{
	constexpr int DOMINANT_DARK_THRESHOLD = 20;			// max(r,g,b) below this is treated as black
	constexpr float DOMINANT_HYSTERESIS = 1.15f;		// new winner must be 15% larger to take over

	// unicolor: 4 bits per channel -> 16x16x16 = 4096 bins
	constexpr int UNI_BITS = 4;
	constexpr int UNI_SIDE = 1 << UNI_BITS;
	constexpr int UNI_BINS = UNI_SIDE * UNI_SIDE * UNI_SIDE;

	// multicolor (per LED area): 3 bits per channel -> 8x8x8 = 512 bins
	constexpr int LED_BITS = 3;
	constexpr int LED_SIDE = 1 << LED_BITS;
	constexpr int LED_BINS = LED_SIDE * LED_SIDE * LED_SIDE;

	template<int BITS>
	inline int binOf(uint8_t r, uint8_t g, uint8_t b)
	{
		constexpr int shift = 8 - BITS;
		return ((r >> shift) << (2 * BITS)) | ((g >> shift) << BITS) | (b >> shift);
	}

	// byte range covered by a bin and its direct neighbours, per channel
	struct ClusterRange
	{
		uint8_t lo[3];
		uint8_t hi[3];

		template<int BITS>
		static ClusterRange make(int bin)
		{
			constexpr int mask = (1 << BITS) - 1;
			constexpr int shift = 8 - BITS;
			const int idx[3] = { (bin >> (2 * BITS)) & mask, (bin >> BITS) & mask, bin & mask };
			ClusterRange c{};
			for (int i = 0; i < 3; i++)
			{
				c.lo[i] = static_cast<uint8_t>(std::max(idx[i] - 1, 0) << shift);
				c.hi[i] = static_cast<uint8_t>(((std::min(idx[i] + 1, mask) + 1) << shift) - 1);
			}
			return c;
		}

		inline bool contains(uint8_t r, uint8_t g, uint8_t b) const
		{
			return r >= lo[0] && r <= hi[0] && g >= lo[1] && g <= hi[1] && b >= lo[2] && b <= hi[2];
		}
	};

	inline bool isDark(uint8_t r, uint8_t g, uint8_t b)
	{
		return std::max({ r, g, b }) < DOMINANT_DARK_THRESHOLD;
	}
}

bool ImageColorAveraging::isUnicolorMode() const
{
	return _mappingType == 1 || _mappingType == 2 || _mappingType == 4;
}

float3 ImageColorAveraging::calcUnicolorDominant(const Image<ColorRgb>& image) const
{
	const uint8_t* imgData = image.rawMem();
	const uint32_t rowSize = image.width() * static_cast<uint32_t>(sizeof(ColorRgb));
	// a dominant color does not need every pixel: sample a grid of about 64k pixels whatever the resolution
	const uint32_t increment = std::max<uint32_t>((_sparseProcessing) ? 2 : 1,
		static_cast<uint32_t>(std::sqrt(static_cast<double>(image.width()) * image.height() / 65536.0)));
	const uint32_t step = increment * static_cast<uint32_t>(sizeof(ColorRgb));

	_uniHistogram.assign(UNI_BINS, 0);

	// pass 1: histogram of non-dark pixels
	uint64_t total = 0, valid = 0;
	for (uint32_t y = 0; y < image.height(); y += increment)
	{
		for (uint32_t o = y * rowSize; o < y * rowSize + rowSize; o += step)
		{
			total++;
			const uint8_t r = imgData[o], g = imgData[o + 1], b = imgData[o + 2];
			if (isDark(r, g, b))
				continue;
			_uniHistogram[binOf<UNI_BITS>(r, g, b)]++;
			valid++;
		}
	}

	// almost everything is black: keep the scene dark using the regular mean
	if (total == 0 || valid * 50 < total)
	{
		_lastUniBin = -1;
		_lastDominantWasDark = true;
		return calcUnicolorForLeds(image);
	}
	_lastDominantWasDark = false;

	// score each bin with its 3x3x3 neighbourhood so colors split across a bin edge are not penalized
	auto score = [&](int bin) -> uint64_t
	{
		const int r = bin >> (2 * UNI_BITS), g = (bin >> UNI_BITS) & (UNI_SIDE - 1), b = bin & (UNI_SIDE - 1);
		uint64_t s = 0;
		for (int dr = -1; dr <= 1; dr++)
			for (int dg = -1; dg <= 1; dg++)
				for (int db = -1; db <= 1; db++)
				{
					const int nr = r + dr, ng = g + dg, nb = b + db;
					if (nr < 0 || ng < 0 || nb < 0 || nr >= UNI_SIDE || ng >= UNI_SIDE || nb >= UNI_SIDE)
						continue;
					s += _uniHistogram[(nr << (2 * UNI_BITS)) | (ng << UNI_BITS) | nb];
				}
		return s;
	};

	int best = -1;
	uint64_t bestScore = 0;
	for (int bin = 0; bin < UNI_BINS; bin++)
	{
		if (_uniHistogram[bin] == 0)
			continue;
		const uint64_t s = score(bin);
		if (s > bestScore)
		{
			bestScore = s;
			best = bin;
		}
	}

	if (_lastUniBin >= 0 && _lastUniBin != best && static_cast<float>(score(_lastUniBin)) * DOMINANT_HYSTERESIS >= static_cast<float>(bestScore))
		best = _lastUniBin;
	_lastUniBin = best;

	// pass 2: linear average of pixels in the winning cluster (winning bin +/- one bin per channel)
	const ClusterRange range = ClusterRange::make<UNI_BITS>(best);
	linalg::vec<uint_fast64_t, 3> sumLinear(0, 0, 0);
	uint64_t count = 0;
	for (uint32_t y = 0; y < image.height(); y += increment)
	{
		for (uint32_t o = y * rowSize; o < y * rowSize + rowSize; o += step)
		{
			const uint8_t r = imgData[o], g = imgData[o + 1], b = imgData[o + 2];
			if (!range.contains(r, g, b) || isDark(r, g, b))
				continue;
			sumLinear += InfiniteProcessing::srgbNonlinearToLinear(byte3(r, g, b));
			count++;
		}
	}

	if (count == 0)
		return calcUnicolorForLeds(image);

	return (static_cast<float3>(sumLinear) / static_cast<float>(count)) / 65535.0f;
}

void ImageColorAveraging::getMulticolorDominantForLeds(std::vector<float3>& ledColors, const Image<ColorRgb>& image) const
{
	for (size_t i = 0; i < _colorsMap.size(); i++)
	{
		ledColors.push_back(calcMulticolorDominant(image, _colorsMap[i], i));
	}
}

float3 ImageColorAveraging::calcMulticolorDominant(const Image<ColorRgb>& image, const std::vector<uint32_t>& colors, size_t ledIndex) const
{
	if (colors.empty())
	{
		return float3{ 0, 0, 0 };
	}

	const uint8_t* imgData = image.rawMem();
	std::array<uint32_t, LED_BINS> hist{};

	// pass 1: histogram of non-dark pixels in this LED's area
	size_t valid = 0;
	for (const uint32_t o : colors)
	{
		const uint8_t r = imgData[o], g = imgData[o + 1], b = imgData[o + 2];
		if (isDark(r, g, b))
			continue;
		hist[binOf<LED_BITS>(r, g, b)]++;
		valid++;
	}

	int& last = _lastLedBins[ledIndex];

	// area is mostly black: regular mean keeps it dark
	if (valid * 4 < colors.size())
	{
		last = -1;
		return calcMulticolorForLeds(image, colors);
	}

	int best = static_cast<int>(std::distance(hist.begin(), std::max_element(hist.begin(), hist.end())));
	if (last >= 0 && last != best && static_cast<float>(hist[last]) * DOMINANT_HYSTERESIS >= static_cast<float>(hist[best]))
		best = last;
	last = best;

	// pass 2: linear average of pixels in the winning cluster (winning bin +/- one bin per channel)
	const ClusterRange range = ClusterRange::make<LED_BITS>(best);
	linalg::vec<uint_fast64_t, 3> sumLinear(0, 0, 0);
	uint32_t count = 0;
	for (const uint32_t o : colors)
	{
		const uint8_t r = imgData[o], g = imgData[o + 1], b = imgData[o + 2];
		if (!range.contains(r, g, b) || isDark(r, g, b))
			continue;
		sumLinear += InfiniteProcessing::srgbNonlinearToLinear(byte3(r, g, b));
		count++;
	}

	if (count == 0)
		return calcMulticolorForLeds(image, colors);

	return (static_cast<float3>(sumLinear) / static_cast<float>(count)) / 65535.0f;
}

/*
*  Scene color mode (unicolor)
*
*  Picks the scene's dominant color and holds it. Brightness changes and shades of the
*  same color are ignored; the held color only changes when the dominant hue moves to a
*  different color family (or between colorful and neutral white/grey) and stays there
*  for SCENE_SWITCH_DELAY. Dark frames never change the held color.
*/

namespace
{
	constexpr float SCENE_HUE_THRESHOLD = 30.0f;				// degrees of hue difference that count as a new color
	constexpr float SCENE_NEUTRAL_SATURATION = 0.20f;		// below this saturation a color is treated as white/grey
	constexpr auto  SCENE_SWITCH_DELAY = std::chrono::milliseconds(1500); // new color must last this long

	struct HueSat { float hue; float sat; };

	HueSat hueSat(const float3& c)
	{
		const float mx = std::max({ c.x, c.y, c.z });
		const float mn = std::min({ c.x, c.y, c.z });
		const float d = mx - mn;
		HueSat r{ 0.0f, (mx > 0.0f) ? d / mx : 0.0f };
		if (d <= 0.0f)
			return r;
		if (mx == c.x)      r.hue = 60.0f * std::fmod((c.y - c.z) / d, 6.0f);
		else if (mx == c.y) r.hue = 60.0f * ((c.z - c.x) / d + 2.0f);
		else                r.hue = 60.0f * ((c.x - c.y) / d + 4.0f);
		if (r.hue < 0.0f) r.hue += 360.0f;
		return r;
	}

	// same color family: both neutral, or both colorful with a close hue
	bool sameColorFamily(const float3& a, const float3& b)
	{
		const HueSat ha = hueSat(a), hb = hueSat(b);
		const bool na = ha.sat < SCENE_NEUTRAL_SATURATION, nb = hb.sat < SCENE_NEUTRAL_SATURATION;
		if (na || nb)
			return na == nb;
		float diff = std::fabs(ha.hue - hb.hue);
		if (diff > 180.0f) diff = 360.0f - diff;
		return diff <= SCENE_HUE_THRESHOLD;
	}
}

float3 ImageColorAveraging::calcUnicolorScene(const Image<ColorRgb>& image) const
{
	const float3 current = calcUnicolorDominant(image);
	const auto now = std::chrono::steady_clock::now();

	// dark frames carry no color information: keep whatever we have
	if (_lastDominantWasDark)
	{
		_candidateValid = false;
		return _sceneValid ? _sceneColor : current;
	}

	if (!_sceneValid)
	{
		_sceneColor = current;
		_sceneValid = true;
		return _sceneColor;
	}

	if (sameColorFamily(current, _sceneColor))
	{
		// same color as the one we hold (any brightness/shade): ignore it
		_candidateValid = false;
		return _sceneColor;
	}

	// a different color: it must stay consistent for SCENE_SWITCH_DELAY before we switch
	if (!_candidateValid || !sameColorFamily(current, _candidateColor))
	{
		_candidateValid = true;
		_candidateSince = now;
	}
	_candidateColor = current;

	if (now - _candidateSince >= SCENE_SWITCH_DELAY)
	{
		_sceneColor = current;
		_candidateValid = false;
	}

	return _sceneColor;
}
