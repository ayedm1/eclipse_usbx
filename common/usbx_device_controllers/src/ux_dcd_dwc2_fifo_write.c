/***************************************************************************
 * Copyright (c) 2024 Microsoft Corporation
 * Copyright (c) 2026-present Eclipse ThreadX contributors
 *
 * This program and the accompanying materials are made available under the
 * terms of the MIT License which is available at
 * https://opensource.org/licenses/MIT.
 *
 * SPDX-License-Identifier: MIT
 **************************************************************************/

/**************************************************************************/
/**************************************************************************/
/**                                                                       */
/** USBX Component                                                        */
/**                                                                       */
/**   DWC2 Controller Driver                                              */
/**                                                                       */
/**************************************************************************/
/**************************************************************************/

#define UX_SOURCE_CODE

/* Include necessary system files.  */

#include "ux_api.h"
#include "ux_dcd_dwc2.h"
#include "ux_utility.h"
#include "ux_device_stack.h"

/**************************************************************************/
/*                                                                        */
/*  FUNCTION                                                RELEASE       */
/*                                                                        */
/*    _ux_dcd_dwc2_fifo_write                              PORTABLE C     */
/*                                                                        */
/*  DESCRIPTION                                                           */
/*                                                                        */
/*    This function will write to the FIFO of a particular endpoint.      */
/*                                                                        */
/*  INPUT                                                                 */
/*                                                                        */
/*    dcd_dwc2                              Pointer to device controller  */
/*    endpoint_index                        Endpoint index                */
/*    fifo_buffer                           Pointer to transfer buffer    */
/*    fifo_length                           Length to write               */
/*                                                                        */
/*  OUTPUT                                                                */
/*                                                                        */
/*    Completion Status                                                   */
/*                                                                        */
/*  CALLS                                                                 */
/*                                                                        */
/*    _ux_utility_short_get                 Get short word                */
/*                                                                        */
/*  CALLED BY                                                             */
/*                                                                        */
/*    DWC2 Controller Driver                                              */
/*                                                                        */
/**************************************************************************/
UINT  _ux_dcd_dwc2_fifo_write(UX_DCD_DWC2 *dcd_dwc2, ULONG endpoint_index, UCHAR * data_pointer,
                              ULONG fifo_length, ULONG last_packet_flag)
{

TX_INTERRUPT_SAVE_AREA
ULONG    fifo_address;
ULONG    fifo_value;

    /* Calculate the address of the FIFO.  */
    fifo_address = UX_DCD_DWC2_DATA_FIFO_OFFSET + (endpoint_index * UX_DCD_DWC2_DATA_FIFO_SIZE);

    /* Number of bytes to read is based on DWORDS.  */
    fifo_length = (fifo_length + 3) / sizeof(ULONG);

    /* Lockout interrupts.  */
    UX_DISABLE

    /* Write one DWORD at a time.  */
    while (fifo_length--)
    {

        /* load the value from the data pointer. This is little/endian agnostic.  */
        fifo_value = _ux_utility_long_get(data_pointer);

        /* Write from FIFO.  */
        _ux_dcd_dwc2_register_write(dcd_dwc2, fifo_address, fifo_value);

        /* Increment the data pointer buffer address.  */
        data_pointer += sizeof(ULONG);

    }

    /* Restore interrupts.  */
    UX_RESTORE

    /* Return successful completion.  */
    return(UX_SUCCESS);
}

