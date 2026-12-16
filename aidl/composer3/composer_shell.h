/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <memory>
#include <mutex>

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>

#include "composer_client_shell.h"
#include "hwc_loader.h"

using namespace aidl::android::hardware::graphics;

class ComposerShell : public composer3::BnComposer {
  public:
    ComposerShell();
    ~ComposerShell();

    int32_t getInitStatus() const { return m_init_status; }

    // binder API
    binder_status_t dump(int fd, const char** args, uint32_t num_args) override;

    // IComposer API
    ndk::ScopedAStatus createClient(std::shared_ptr<composer3::IComposerClient>* client) override;
    ndk::ScopedAStatus getCapabilities(std::vector<composer3::Capability>* caps) override;

  protected:
    ndk::SpAIBinder createBinder() override;

  private:
    bool waitForLastComposerClientDestroyedLocked(std::unique_lock<std::mutex>& lock);
    void onComposerClientDestroyed();

    std::mutex m_mutex;
    std::condition_variable m_condition;
    std::weak_ptr<ComposerClientShell> m_composer_client;
    std::unique_ptr<HwcLoader> m_loader;
    int32_t m_init_status;
};
