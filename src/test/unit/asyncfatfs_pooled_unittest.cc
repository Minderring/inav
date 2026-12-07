/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/time.h"
#include "drivers/sdcard/sdcard.h"
#include "io/asyncfatfs/asyncfatfs.h"
}

namespace {
constexpr unsigned sectorSize = 512;
using Sector = std::array<uint8_t, sectorSize>;
std::vector<Sector> disk;
sdcard_operationCompleteCallback_c pendingCallback;
sdcardBlockOperation_e operation;
uint32_t blockIndex, callbackData;
uint8_t *sectorBuffer;

bool queueOperation(sdcardBlockOperation_e op, uint32_t index, uint8_t *buffer,
    sdcard_operationCompleteCallback_c callback, uint32_t arg)
{
    if (pendingCallback || index >= disk.size()) {
        return false;
    }
    operation = op;
    blockIndex = index;
    sectorBuffer = buffer;
    pendingCallback = callback;
    callbackData = arg;
    return true;
}

void formatCard()
{
    // Partition at sector 1 with 8192 sectors, one sector per cluster and two FAT16 copies.
    disk.assign(8193, Sector{});
    mbrPartitionEntry_t partition{};
    partition.lbaBegin = 1;
    partition.numSectors = 8192;
    partition.type = MBR_PARTITION_TYPE_FAT16;
    std::memcpy(disk[0].data() + 446, &partition, sizeof(partition));

    fatVolumeID_t volume{};
    volume.bytesPerSector = sectorSize;
    volume.sectorsPerCluster = 1;
    volume.reservedSectorCount = 1;
    volume.numFATs = 2;
    volume.rootEntryCount = 16;
    volume.totalSectors16 = partition.numSectors;
    volume.FATSize16 = 32;
    volume.media = 0xf8;
    std::memcpy(disk[1].data(), &volume, sizeof(volume));
    disk[0][510] = disk[1][510] = 0x55;
    disk[0][511] = disk[1][511] = 0xaa;
    const uint16_t reservedEntries[] = {0xfff8, 0xffff};
    std::memcpy(disk[2].data(), reservedEntries, sizeof(reservedEntries));
    disk[34] = disk[2];
}

template <typename Predicate>
bool pollUntil(Predicate done)
{
    for (unsigned i = 0; i < 30000; ++i) {
        if (done()) {
            return true;
        }
        afatfs_poll();
    }
    return false;
}

bool mountCard()
{
    afatfs_init();
    return pollUntil([] { return afatfs_getFilesystemState() == AFATFS_FILESYSTEM_STATE_READY; });
}

afatfsFilePtr_t openedFile;
void opened(afatfsFilePtr_t file) { openedFile = file; }

afatfsFilePtr_t openFile(const char *name, const char *mode)
{
    openedFile = nullptr;
    if (!afatfs_fopen(name, mode, opened)) {
        return nullptr;
    }
    pollUntil([] { return openedFile != nullptr; });
    return openedFile;
}

bool unmountCard()
{
    return pollUntil([] { return afatfs_destroy(false); });
}

bool finished;
void markFinished() { finished = true; }

} // namespace

extern "C" {
// No RTC is required to validate on-disk data allocation.
bool rtcGetDateTimeLocal(dateTime_t *) { return false; }

bool sdcard_readBlock(uint32_t index, uint8_t *buffer, sdcard_operationCompleteCallback_c callback, uint32_t arg)
{
    return queueOperation(SDCARD_BLOCK_OPERATION_READ, index, buffer, callback, arg);
}
sdcardOperationStatus_e sdcard_writeBlock(uint32_t index, uint8_t *buffer, sdcard_operationCompleteCallback_c callback, uint32_t arg)
{
    return queueOperation(SDCARD_BLOCK_OPERATION_WRITE, index, buffer, callback, arg)
        ? SDCARD_OPERATION_IN_PROGRESS : SDCARD_OPERATION_BUSY;
}
sdcardOperationStatus_e sdcard_beginWriteBlocks(uint32_t, uint32_t) { return SDCARD_OPERATION_SUCCESS; }
bool sdcard_poll()
{
    if (pendingCallback) {
        if (operation == SDCARD_BLOCK_OPERATION_READ) {
            std::memcpy(sectorBuffer, disk[blockIndex].data(), sectorSize);
        } else {
            std::memcpy(disk[blockIndex].data(), sectorBuffer, sectorSize);
        }
        const auto callback = pendingCallback;
        pendingCallback = nullptr;
        callback(operation, blockIndex, sectorBuffer, callbackData);
    }
    return true;
}
}

TEST(AsyncFatfsPooled, InterleavedLogsSurviveRemountAndUnlink)
{
    formatCard();
    ASSERT_TRUE(mountCard());
    const char *names[] = {"LOG00001.TXT", "LOG00001.TLM"};
    std::vector<uint8_t> expected[2];
    afatfsFilePtr_t files[2];
    size_t written[2] = {};
    for (unsigned file = 0; file < 2; ++file) {
        files[file] = openFile(names[file], "ap");
        ASSERT_NE(nullptr, files[file]);
        // Each file crosses three 128 KiB FAT16 supercluster boundaries.
        expected[file].resize(3 * 128 * 1024 + 37 + file);
        for (size_t i = 0; i < expected[file].size(); ++i) {
            expected[file][i] = static_cast<uint8_t>((i / 101) ^ (i + file * 73));
        }
    }
    ASSERT_TRUE(pollUntil([&] {
        for (unsigned file = 0; file < 2; ++file) {
            const size_t length = std::min<size_t>(487, expected[file].size() - written[file]);
            written[file] += afatfs_fwrite(files[file], expected[file].data() + written[file], length);
        }
        return written[0] == expected[0].size() && written[1] == expected[1].size();
    }));
    ASSERT_FALSE(afatfs_isFull());
    ASSERT_TRUE(unmountCard());
    ASSERT_TRUE(mountCard());

    for (unsigned file = 0; file < 2; ++file) {
        auto handle = openFile(names[file], "r+");
        ASSERT_NE(nullptr, handle);
        std::vector<uint8_t> result(expected[file].size());
        size_t bytes = 0;
        ASSERT_TRUE(pollUntil([&] {
            bytes += afatfs_fread(handle, result.data() + bytes, result.size() - bytes);
            return bytes == result.size();
        }));
        EXPECT_EQ(expected[file], result);
        EXPECT_TRUE(afatfs_feof(handle));

        // Releasing the first fragmented chain must leave the second file readable.
        finished = false;
        ASSERT_TRUE(pollUntil([&] { return afatfs_funlink(handle, markFinished); }));
        ASSERT_TRUE(pollUntil([] { return finished; }));
    }
    EXPECT_TRUE(unmountCard());
}

TEST(AsyncFatfsPooled, TruncatedLogCanBeRewrittenWithShorterData)
{
    formatCard();
    ASSERT_TRUE(mountCard());
    auto handle = openFile("SHORT.TLM", "ap");
    ASSERT_NE(nullptr, handle);
    const uint8_t first[] = {1, 2, 3, 4, 5};
    ASSERT_TRUE(pollUntil([&] { return afatfs_fwrite(handle, first, sizeof(first)) == sizeof(first); }));

    openedFile = nullptr;
    ASSERT_TRUE(pollUntil([&] { return afatfs_ftruncate(handle, opened); }));
    ASSERT_TRUE(pollUntil([] { return openedFile != nullptr; }));
    const uint8_t replacement[] = {6, 7, 8};
    ASSERT_TRUE(pollUntil([&] { return afatfs_fwrite(handle, replacement, sizeof(replacement)) == sizeof(replacement); }));
    ASSERT_TRUE(unmountCard());
    ASSERT_TRUE(mountCard());

    handle = openFile("SHORT.TLM", "r");
    ASSERT_NE(nullptr, handle);
    uint8_t readback[sizeof(first)] = {};
    uint32_t count = 0;
    ASSERT_TRUE(pollUntil([&] {
        count = afatfs_fread(handle, readback, sizeof(readback));
        return count != 0;
    }));
    EXPECT_EQ(sizeof(replacement), count);
    EXPECT_EQ(0, std::memcmp(readback, replacement, sizeof(replacement)));
    EXPECT_TRUE(afatfs_feof(handle));
    EXPECT_TRUE(unmountCard());
}
