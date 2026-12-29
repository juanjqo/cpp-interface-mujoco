/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "opened_files.h"
#import <Cocoa/Cocoa.h>
#import <CoreServices/CoreServices.h>
#include <utility>

static std::vector<std::string> opened_files;  // the events are processed in the main thread

@interface MujocoStageOpenedFiles : NSObject
- (void)appWillFinishLaunching:(NSNotification*)notification;
- (void)openFiles:(NSAppleEventDescriptor*)event withReplyEvent:(NSAppleEventDescriptor*)reply;
@end

@implementation MujocoStageOpenedFiles

// GLFW has the delegate of the app, which does not open files. The handler is installed when AppKit has already installed its own,
// and before the event of the first file
- (void)appWillFinishLaunching:(NSNotification*)notification
{
    (void)notification;
    [[NSAppleEventManager sharedAppleEventManager] setEventHandler:self
                                                       andSelector:@selector(openFiles:withReplyEvent:)
                                                     forEventClass:kCoreEventClass
                                                        andEventID:kAEOpenDocuments];
}

- (void)openFiles:(NSAppleEventDescriptor*)event withReplyEvent:(NSAppleEventDescriptor*)reply
{
    (void)reply;
    NSAppleEventDescriptor* list = [[event paramDescriptorForKeyword:keyDirectObject] coerceToDescriptorType:typeAEList];
    for (NSInteger i = 1; i <= [list numberOfItems]; i++)
    {
        NSURL* url = [[[list descriptorAtIndex:i] coerceToDescriptorType:typeFileURL] fileURLValue];
        if ([url isFileURL])
            opened_files.push_back([url fileSystemRepresentation]);
    }
}

@end

void listen_to_opened_files()
{
    static MujocoStageOpenedFiles* const listener = [[MujocoStageOpenedFiles alloc] init];  // until the program ends
    [[NSNotificationCenter defaultCenter] addObserver:listener
                                             selector:@selector(appWillFinishLaunching:)
                                                 name:NSApplicationWillFinishLaunchingNotification
                                               object:nil];
}

std::vector<std::string> take_opened_files()
{
    return std::exchange(opened_files, {});
}
