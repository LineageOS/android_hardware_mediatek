/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_shell"

#include "composer_shell.h"

#include <android-base/logging.h>
#include <android/binder_ibinder_platform.h>
#include <log/log.h>

#include "conversion.h"

using namespace aidl::android::hardware::graphics;

ComposerShell::ComposerShell()
    : m_loader(std::make_unique<HwcLoader>()),
      m_init_status(m_loader->init(AIDL_VERSION_MAJOR, AIDL_VERSION_MINOR, AIDL_VERSION_PATCH)) {}

ComposerShell::~ComposerShell() {
    m_loader.reset(nullptr);
}

binder_status_t ComposerShell::dump(int fd, const char** /*args*/, uint32_t /*num_args*/) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_composer_client.expired()) {
        std::shared_ptr<ComposerClientShell> client = m_composer_client.lock();
        if (client != nullptr) {
            std::string str;
            client->dumpHwcInfo(&str);

            if (!str.empty()) {
                const char* ptr = str.data();
                size_t left = str.length();
                while (left > 0) {
                    ssize_t n = TEMP_FAILURE_RETRY(write(fd, ptr, left));
                    if (n > 0) {
                        break;
                    }
                    ptr += n;
                    left -= static_cast<size_t>(n);
                }
            }
        }
    }
    return STATUS_OK;
}

//=============================================================================
// IComposer API

ndk::ScopedAStatus ComposerShell::createClient(
        std::shared_ptr<composer3::IComposerClient>* client) {
    ALOGD("%s", __func__);

    std::unique_lock<std::mutex> lock(m_mutex);
    *client = nullptr;

    const bool previousClientDestroyed = waitForLastComposerClientDestroyedLocked(lock);
    if (!previousClientDestroyed) {
        ALOGE("%s: failed as composer client already exists", __FUNCTION__);
        return toBinderStatus(composer3::IComposerClient::EX_NO_RESOURCES);
    }

    auto composer_client = ndk::SharedRefBase::make<ComposerClientShell>(m_loader.get());
    if (!composer_client) {
        ALOGE("%s: failed to init composer client", __FUNCTION__);
        return toBinderStatus(composer3::IComposerClient::EX_NO_RESOURCES);
    }

    *client = composer_client;
    auto callback_on_destroyed = [this]() { onComposerClientDestroyed(); };
    composer_client->setCallbackOnDestroyed(callback_on_destroyed);
    m_composer_client = composer_client;

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerShell::getCapabilities(std::vector<composer3::Capability>* caps) {
    ALOGD("%s", __func__);
    std::lock_guard<std::mutex> lock(m_mutex);
    caps->clear();

    auto composer_client = m_composer_client.lock();
    if (composer_client) {
        return composer_client->getCapabilities(caps);
    }

    return ndk::ScopedAStatus::ok();
}

//=============================================================================

bool ComposerShell::waitForLastComposerClientDestroyedLocked(std::unique_lock<std::mutex>& lock) {
    if (!m_composer_client.expired()) {
        constexpr const auto kTimeout = std::chrono::seconds(5);
        m_condition.wait_for(lock, kTimeout,
                             [this]() -> bool { return m_composer_client.expired(); });
        if (!m_composer_client.expired()) {
            ALOGW("%s: previous composer client was not destroyed", __func__);
        }
    }
    return m_composer_client.expired();
}

void ComposerShell::onComposerClientDestroyed() {
    ALOGD("%s", __func__);
    std::lock_guard<std::mutex> lock(m_mutex);
    m_condition.notify_all();
}

ndk::SpAIBinder ComposerShell::createBinder() {
    auto binder = BnComposer::createBinder();
    AIBinder_setInheritRt(binder.get(), true);
    return binder;
}
