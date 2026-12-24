/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The light beside a camera, frame by frame
 */

#include "flash_light.h"

#include <algorithm>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <string.h>
#include <unistd.h>

#include <libcamera/base/log.h>
#include <libcamera/base/unique_fd.h>

using namespace std::chrono_literals;

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace camss {

namespace {

constexpr const char *kLeds = "/sys/class/leds/";

/* Longer than any use: a picture, or the measures before it */
constexpr uint32_t kTimeoutUs = 1500000;
constexpr utils::Duration kStale = 800ms;

/* Changes the statistics of a frame can still ask for */
constexpr size_t kChangesKept = 16;

} /* namespace */

bool FlashLight::find()
{
	DIR *dir = opendir(kLeds);
	if (!dir)
		return false;

	for (struct dirent *entry = readdir(dir); entry; entry = readdir(dir)) {
		const std::string path = kLeds + std::string(entry->d_name) + "/";
		if (entry->d_name[0] != '.' && !access((path + "flash_strobe").c_str(), F_OK)) {
			path_ = path;
			break;
		}
	}
	closedir(dir);

	/* As bright as the torch of the quick settings: two thirds */
	if (exists())
		torchLevel_ = std::max(1U, read("max_brightness") * 2 / 3);

	return exists();
}

int FlashLight::write(const char *attribute, uint32_t value) const
{
	const std::string str = std::to_string(value);
	UniqueFD fd(open((path_ + attribute).c_str(), O_WRONLY | O_CLOEXEC));

	if (!fd.isValid() || ::write(fd.get(), str.data(), str.size()) < 0) {
		int ret = -errno;
		LOG(Camss, Error) << "Failed to set " << path_ << attribute
				  << " to " << value << ": " << strerror(-ret);
		return ret;
	}

	return 0;
}

uint32_t FlashLight::read(const char *attribute) const
{
	std::ifstream file(path_ + attribute);
	uint32_t value = 0;

	return file >> value ? value : 0;
}

void FlashLight::reset()
{
	set(0, 0);
	setTorch(false);
	changes_.clear();
}

void FlashLight::set(uint32_t level, int64_t frame)
{
	if (!exists() || level == level_)
		return;

	if (level) {
		if (!level_)
			write("flash_timeout", kTimeoutUs);
		write("flash_brightness", level);
	}
	if (!level || !level_) {
		write("flash_strobe", level ? 1 : 0);
		since_ = utils::clock::now();
	}

	LOG(Camss, Debug) << "Light " << level << " from frame " << frame;

	level_ = level;
	changes_.push_back({ frame, level });
	if (changes_.size() > kChangesKept)
		changes_.pop_front();
}

void FlashLight::setTorch(bool on)
{
	if (!exists() || on == torch_)
		return;

	write("brightness", on ? torchLevel_ : 0);
	torch_ = on;
}

bool FlashLight::stale() const
{
	return level_ && utils::clock::now() - since_ > kStale;
}

uint32_t FlashLight::at(int64_t frame) const
{
	uint32_t level = 0;

	for (const Change &change : changes_) {
		if (change.frame > frame)
			break;
		if (frame < change.frame + kDelay)
			return kLightMixed;
		level = change.level;
	}

	return level;
}

} /* namespace camss */

} /* namespace libcamera */
