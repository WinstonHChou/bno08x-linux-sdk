# Build-only, fail-closed patches to pinned CEVA v1.4.0. Never modify a user's
# checkout. Upstream license and attribution remain attached to each source.
function(sh2_replace variable old new)
  string(FIND "${${variable}}" "${old}" position)
  if(position EQUAL -1)
    message(FATAL_ERROR "Unsupported SH-2 source: safety patch anchor not found: ${old}")
  endif()
  string(REPLACE "${old}" "${new}" result "${${variable}}")
  set(${variable} "${result}" PARENT_SCOPE)
endfunction()

function(bno08x_patch_sh2 source destination)
  file(MAKE_DIRECTORY "${destination}")
  file(READ "${source}/sh2.c" sh2)
  set(hooks "/* Modified by bno08x-linux-sdk: bounds checks, finite deadlines and cancellation.\n * Original upstream copyright and license follow. See cmake/PatchSh2.cmake. */\nextern int bno08x_sh2_cancelled(void);\n")
  string(PREPEND sh2 "${hooks}")
  sh2_replace(sh2 "((pOp->timeout_us == 0) ||\n            ((now_us-start_us) < pOp->timeout_us))"
    "(!bno08x_sh2_cancelled()) &&\n           ((now_us-start_us) < (pOp->timeout_us ? pOp->timeout_us : 1000000u))")
  sh2_replace(sh2 "(!pSh2->resetComplete))" "(!pSh2->resetComplete) && !bno08x_sh2_cancelled())")
  sh2_replace(sh2 "if (reportLen == 0) {" "if ((reportLen == 0) || (reportLen > len - cursor)) {")
  sh2_replace(sh2 "opCompleted(pSh2, SH2_OK);\n    }\n\n    // Store the contents from this response"
    "opCompleted(pSh2, SH2_OK);\n        return;\n    }\n\n    // Store the contents from this response")
  sh2_replace(sh2 "opCompleted(pSh2, SH2_ERR_IO);\n    }\n    \n    // store first word"
    "opCompleted(pSh2, SH2_ERR_IO);\n        return;\n    }\n    \n    // store first word")
  set(start "    // store first word, if we have room")
  set(end "    // If read is done, complete the operation")
  string(FIND "${sh2}" "${start}" begin)
  string(FIND "${sh2}" "${end}" finish)
  if(begin LESS 0 OR finish LESS begin)
    message(FATAL_ERROR "Cannot locate SH-2 FRS safety patch")
  endif()
  string(SUBSTRING "${sh2}" 0 ${begin} prefix)
  string(SUBSTRING "${sh2}" ${finish} -1 suffix)
  set(bounds [=[    // SDK safety patch: zero capacity is never an unbounded destination.
    uint16_t count = FRS_READ_DATALEN(resp->len_status);
    uint16_t capacity = *(pSh2->opData.getFrs.pWords);
    if (count > 2 || offset > capacity || count > capacity - offset) {
        *(pSh2->opData.getFrs.pWords) = 0;
        opCompleted(pSh2, SH2_ERR_IO);
        return;
    }
    if (count > 0) pSh2->opData.getFrs.pData[offset] = resp->data0;
    if (count > 1) pSh2->opData.getFrs.pData[offset+1] = resp->data1;
    pSh2->opData.getFrs.nextOffset = offset + count;

]=])
  set(sh2 "${prefix}${bounds}${suffix}")
  file(WRITE "${destination}/sh2.c" "${sh2}")

  file(READ "${source}/shtp.c" shtp)
  string(PREPEND shtp "${hooks}")
  sh2_replace(shtp "    cursor = 0;\n    remaining = len;"
    "    uint32_t started = pShtp->pHal->getTimeUs(pShtp->pHal);\n    cursor = 0;\n    remaining = len;")
  sh2_replace(shtp "        while (status == 0)\n        {"
    "        while (status == 0)\n        {\n            if (bno08x_sh2_cancelled() ||\n                (uint32_t)(pShtp->pHal->getTimeUs(pShtp->pHal)-started) >= 1000000u)\n                return SH2_ERR_TIMEOUT;")
  sh2_replace(shtp "    if (seq != pShtp->chan[chan].nextInSeq){"
    "    if (chan >= SHTP_MAX_CHANS) return;\n    if (seq != pShtp->chan[chan].nextInSeq){")
  file(WRITE "${destination}/shtp.c" "${shtp}")
endfunction()
